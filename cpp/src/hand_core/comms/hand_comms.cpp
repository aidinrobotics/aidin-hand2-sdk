#include "hand_core/comms/hand_comms.hpp"

#include <linux/can.h>
// if_nameindex for the "auto" scan
#include <net/if.h>
#include <time.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include "hand_core/comms/state_machine/cia402.hpp"  // ControlWordMode, compute_control_word, control_word_reached
#include "hand_core/util/monotonic_clock.hpp"
#include "logging/log.hpp"

namespace aidin_hand2
{

namespace
{

// interface_name that makes activate() scan for this side's CAN interface
constexpr char kAutoInterface[] = "auto";

// Lists the "can*" interfaces in whatever order the kernel gives them
std::vector<std::string> list_can_interfaces()
{
  std::vector<std::string> interfaces;
  struct if_nameindex* name_index = if_nameindex();
  if (name_index == nullptr) return interfaces;
  for (struct if_nameindex* entry = name_index; entry->if_index != 0 || entry->if_name != nullptr; ++entry) {
    if (entry->if_name != nullptr && std::strncmp(entry->if_name, "can", 3) == 0) {
      interfaces.emplace_back(entry->if_name);
    }
  }
  if_freenameindex(name_index);
  return interfaces;
}

}  // namespace

HandComms::HandComms(HandConfig config, std::size_t actuator_count)
: config_(std::move(config)), protocol_(config_.hand_side)
{
  const auto bound = static_cast<int>(std::min(actuator_count, kActuatorCount));
  for (const int actuator_index : config_.disabled_actuators) {
    if (actuator_index < 0 || actuator_index >= bound) {
      log_warn(config_.hand_side, "disabled_actuators: ignoring out-of-range index " + std::to_string(actuator_index));
      continue;
    }
    actuator_disabled_[static_cast<std::size_t>(actuator_index)] = true;
  }
}

HandComms::~HandComms() = default;

std::size_t HandComms::disabled_actuator_count() const noexcept
{
  std::size_t count = 0;
  for (const bool disabled : actuator_disabled_) {
    if (disabled) ++count;
  }
  return count;
}

Status HandComms::discover_interface()
{
  const std::vector<std::string> candidates = list_can_interfaces();
  if (candidates.empty()) {
    return {error_code::kAutoNoInterface, "no CAN interface found for auto-discovery"};
  }
  constexpr int  kObserveIterations       = 15;
  constexpr long kObserveSleepNanoseconds = 10000000L;
  const char* side_name = config_.hand_side == HandSide::Left ? "left" : "right";
  for (const std::string& candidate : candidates) {
    canfd::Transport probe;
    if (!probe.open(candidate).ok()) {
      log_debug(config_.hand_side, "auto-discovery: cannot open " + candidate + ", skipping");
      continue;
    }
    if (!probe.set_id_filters(protocol_.rx_filters())) {
      log_debug(config_.hand_side, "auto-discovery: cannot filter " + candidate + ", skipping");
      continue;
    }
    bool observed = false;
    canfd::StateFrames scratch{};
    canfd_frame frame{};
    for (int iteration = 0; iteration < kObserveIterations && !observed; ++iteration) {
      while (probe.recv(frame)) {
        if (protocol_.decode(frame, scratch) == canfd::DecodeResult::Decoded) { observed = true; break; }
      }
      timespec pause{0, kObserveSleepNanoseconds};
      nanosleep(&pause, nullptr);
    }
    if (observed) {
      config_.interface_name = candidate;
      log_info(config_.hand_side,
               std::string("auto-discovery: ") + side_name + " hand found on " + candidate);
      return {};
    }
    log_debug(config_.hand_side, std::string("auto-discovery: no ") + side_name + " hand on " + candidate);
  }
  return {error_code::kAutoNoHand,
          std::string("no ") + side_name + " hand found on any CAN interface for auto-discovery"};
}

Status HandComms::activate()
{
  if (config_.interface_name == kAutoInterface) {
    if (const Status discovered = discover_interface(); !discovered.ok()) {
      return discovered;
    }
  }
  Status st = transport_.open(config_.interface_name);
  if (!st.ok()) {
    return st;
  }
  if (!transport_.set_id_filters(protocol_.rx_filters())) {
    const int filter_errno = errno;
    transport_.close();
    return {error_code::kInterfaceOpenFailed, "CAN interface '" + config_.interface_name +
                                                  "' could not be opened (" +
                                                  std::generic_category().message(filter_errno) + ")"};
  }
  constexpr int  kProbeIterations       = 15;
  constexpr long kProbeSleepNanoseconds = 10000000L;
  log_debug(config_.hand_side, "probing " + config_.interface_name + " for a conflicting master");
  canfd_frame probe_frame{};
  for (int iteration = 0; iteration < kProbeIterations; ++iteration) {
    while (transport_.recv(probe_frame)) {
      if (protocol_.decode(probe_frame, rx_frames_) == canfd::DecodeResult::ConflictingCommand) {
        transport_.close();
        return {error_code::kOtherMaster,
                "another master is commanding this hand on " + config_.interface_name};
      }
    }
    timespec probe_sleep{0, kProbeSleepNanoseconds};
    nanosleep(&probe_sleep, nullptr);
  }
  // A new session starts without the previous socket's observations
  rx_frames_ = {};
  quick_stop_seen_high_ = {};
  last_control_word_ = {};
  for (LinkTracker& tracker : receive_trackers_) tracker.reset();
  transmit_tracker_.reset();
  frames_seen_ = 0;
  last_receive_anomaly_ = canfd::DecodeResult::Decoded;
  cycles_since_conflicting_command_ = UINT32_MAX;
  last_transmit_errno_ = 0;
  homing_.cancel();
  tick_sync_.reset();

  // TX headers are set once here, encode() filling only the payload
  protocol_.init_tx(tx_frames_);
  log_debug(config_.hand_side, "comms ready on " + config_.interface_name +
            ", RX filters and TX headers set, no conflicting master");
  return {};
}

void HandComms::deactivate() noexcept
{
  const bool was_open = transport_.is_open();
  transport_.close();
  if (was_open) log_debug(config_.hand_side, "CAN socket closed on " + config_.interface_name);
}

bool HandComms::start_homing()
{
  if (!is_active()) {
    return false;
  }
  homing_.start(actuator_disabled_);
  return true;
}

bool HandComms::quick_stop_attained() const noexcept
{
  for (std::size_t actuator_index = 0; actuator_index < kActuatorCount; ++actuator_index) {
    if (quick_stop_pending(actuator_index)) return false;
  }
  return true;
}

bool HandComms::quick_stop_pending(std::size_t actuator_index) const noexcept
{
  // A disabled actuator is held at Shutdown and never receives a quick stop
  if (actuator_disabled_[actuator_index]) return false;
  // An actuator never seen with bit5 high was never enabled
  if (!quick_stop_seen_high_[actuator_index]) return false;
  // A faulted drive holds no torque, and its bit5 is undefined
  if (rx_frames_.status_word[actuator_index] & status_word::kFault) return false;
  // bit5 is active low, 1 = quick stop not reached yet
  return (rx_frames_.status_word[actuator_index] & status_word::kQuickStopActive) != 0;
}

bool HandComms::drives_enabled() const noexcept
{
  return status_word::enable_settled(rx_frames_.status_word, rx_frames_.error_code,
                                     actuator_disabled_);
}

bool HandComms::read(HandSnapshot& hand_state, ActuatorStatus& actuator_status)
{
  if (!is_active()) {
    return false;
  }
  // Every frame seen so far ages by one cycle, and an arrival below resets it
  advance_receive_trackers();
  drain_receive_queue();
  for (std::size_t actuator_index = 0; actuator_index < kActuatorCount; ++actuator_index) {
    if (rx_frames_.status_word[actuator_index] & status_word::kQuickStopActive) quick_stop_seen_high_[actuator_index] = true;
  }
  protocol_.frames_to_hand_state(rx_frames_, hand_state);
  protocol_.frames_to_actuator_status(rx_frames_, actuator_status);
  // A disabled actuator's status word must not reach the logs
  for (std::size_t actuator_index = 0; actuator_index < kActuatorCount; ++actuator_index) {
    if (!actuator_disabled_[actuator_index]) continue;
    actuator_status.error_code[actuator_index] = ActuatorErrorCode::None;
    actuator_status.enabled[actuator_index]    = false;
  }
  return true;
}

void HandComms::advance_receive_trackers() noexcept
{
  for (LinkTracker& tracker : receive_trackers_) tracker.advance();
  if (cycles_since_conflicting_command_ < UINT32_MAX) ++cycles_since_conflicting_command_;
}

void HandComms::drain_receive_queue()
{
  // Drains the RX queue, keeping the latest frame per id
  // Only Decoded counts as an arrival
  canfd_frame received_frame{};
  std::int64_t received_ns = 0;
  std::int64_t hardware_ns = 0;

  // The receive stamps are CLOCK_REALTIME, the loop's schedule CLOCK_MONOTONIC
  const std::int64_t realtime_to_monotonic = now_nanoseconds() - system_nanoseconds();
  while (transport_.recv(received_frame, received_ns, hardware_ns)) {
    canfd::StateFrame frame{};
    const canfd::DecodeResult decode_result = protocol_.decode(received_frame, rx_frames_, frame);
    if (decode_result == canfd::DecodeResult::Decoded) {
      record_arrival(frame, received_ns);
      // Every frame refines the adapter clock map, and 0x121 is the first frame of each hand tick
      const std::int64_t received_monotonic_ns = received_ns + realtime_to_monotonic;
      tick_sync_.on_frame(received_monotonic_ns, hardware_ns);
      if (frame == canfd::StateFrame::Position) {
        tick_sync_.on_tick_frame(received_monotonic_ns, hardware_ns);
      }
    } else if (decode_result == canfd::DecodeResult::ConflictingCommand) {
      last_receive_anomaly_ = decode_result;
      cycles_since_conflicting_command_ = 0;
    }
  }
}

namespace
{

// The loss window of one state frame: 0x124 has its own
std::uint32_t frame_loss_cycles(std::size_t frame_index, std::uint32_t loss_cycles,
                                std::uint32_t status_word_loss_cycles) noexcept
{
  return frame_index == static_cast<std::size_t>(canfd::StateFrame::StatusWord) ? status_word_loss_cycles : loss_cycles;
}

}  // namespace

std::uint16_t HandComms::frames_lost(std::uint32_t loss_cycles, std::uint32_t status_word_loss_cycles) const noexcept
{
  std::uint16_t lost = 0;
  for (std::size_t frame_index = 0; frame_index < canfd::kStateFrameCount; ++frame_index) {
    if (receive_trackers_[frame_index].lost(frame_loss_cycles(frame_index, loss_cycles, status_word_loss_cycles))) {
      lost |= static_cast<std::uint16_t>(1U << frame_index);
    }
  }
  return lost;
}

bool HandComms::transmit_lost(std::uint32_t loss_cycles) const noexcept
{
  return transmit_tracker_.lost(loss_cycles);
}

void HandComms::reset_transmit_tracker() noexcept
{
  transmit_tracker_.reset();
}

void HandComms::fill_comms_health(CommsHealthSnapshot& health, std::uint32_t loss_cycles,
                                  std::uint32_t status_word_loss_cycles) const noexcept
{
  for (std::size_t frame_index = 0; frame_index < canfd::kStateFrameCount; ++frame_index) {
    const std::uint32_t window = frame_loss_cycles(frame_index, loss_cycles, status_word_loss_cycles);
    health.receive_status[frame_index] = receive_trackers_[frame_index].status(window);
    health.receive_interval_ms[frame_index] = receive_trackers_[frame_index].interval_ms(window);
  }
  health.transmit_status[0] = transmit_tracker_.status(loss_cycles);
  health.transmit_interval_ms[0] = transmit_tracker_.interval_ms(loss_cycles);
}

void HandComms::record_arrival(canfd::StateFrame frame, std::int64_t received_ns) noexcept
{
  const auto frame_index = static_cast<std::size_t>(frame);
  frames_seen_ |= static_cast<std::uint16_t>(1U << frame_index);
  receive_trackers_[frame_index].record(received_ns);
}

// ------------------------------- Link tracker -------------------------------

void HandComms::LinkTracker::arm() noexcept
{
  if (armed_) return;
  armed_ = true;
  cycles_since_ = 0;
}

void HandComms::LinkTracker::advance() noexcept
{
  if (armed_ && cycles_since_ < UINT32_MAX) ++cycles_since_;
}

void HandComms::LinkTracker::record(std::int64_t time_ns) noexcept
{
  interval_ns_ = seen_ ? time_ns - last_ns_ : -1;
  last_ns_ = time_ns;
  seen_ = true;
  armed_ = true;
  cycles_since_ = 0;
}

void HandComms::LinkTracker::reset() noexcept
{
  *this = LinkTracker{};
}

bool HandComms::LinkTracker::lost(std::uint32_t loss_cycles) const noexcept
{
  return armed_ && cycles_since_ > loss_cycles;
}

CommsStatus HandComms::LinkTracker::status(std::uint32_t loss_cycles) const noexcept
{
  if (!armed_) return CommsStatus::Inactive;
  return lost(loss_cycles) ? CommsStatus::Lost : CommsStatus::Ok;
}

float HandComms::LinkTracker::interval_ms(std::uint32_t loss_cycles) const noexcept
{
  if (status(loss_cycles) != CommsStatus::Ok || interval_ns_ < 0) return std::numeric_limits<float>::quiet_NaN();
  return static_cast<float>(static_cast<double>(interval_ns_) / 1000000.0);
}

namespace
{

// The pause between command frames, longer than a 64 byte frame (0.155 ms) plus the USB spread between two sends
constexpr long kFrameGapNs = 300000;

// Added to a frame's bus time for the spread of the adapter's USB send delay between two frames
constexpr long kFrameMarginNs = 70000;

// The time a CAN FD frame with bit rate switch spends on the hand bus, 1 Mbit/s nominal and 5 Mbit/s data
// Nominal: SOF, id, RRS, IDE, FDF, res, BRS (17 bits) and ACK, delimiters, EOF, IFS (12), with stuff bits about 32
// Data: ESI, DLC, the payload, stuff count and CRC, plus a fifth for stuff bits. 64 bytes: about 0.16 ms
constexpr long kNominalBitNs = 1000;
constexpr long kDataBitNs    = 200;
constexpr long kNominalBits  = 32;

long frame_bus_time_ns(const canfd_frame& frame) noexcept
{
  const long crc_bits = frame.len <= 16 ? 17 : 21;
  const long data_bits = (1 + 4 + 8L * frame.len + 4 + crc_bits) * 6 / 5;
  return kNominalBits * kNominalBitNs + data_bits * kDataBitNs;
}

// Sleeps until the next command frame of one cycle is due and returns that time, previous being the frame just sent
// Due kFrameGapNs after previous_due_ns, and no sooner than previous's bus time plus kFrameMarginNs from now
long wait_for_next_frame(long previous_due_ns, const canfd_frame& previous) noexcept
{
  const long spacing_ns = std::min(frame_bus_time_ns(previous) + kFrameMarginNs, kFrameGapNs);
  const long due_ns = std::max(previous_due_ns + kFrameGapNs, now_nanoseconds() + spacing_ns);
  sleep_until_nanoseconds(due_ns);
  return due_ns;
}

}  // namespace

bool HandComms::write(const canfd::CommandFrames& command_frames, TransmitMode mode)
{
  if (!is_active()) {
    return false;
  }

  // Quick stop wins over everything, cancelling a running homing without resuming it
  ControlWordMode control_word_mode = ControlWordMode::Enable;
  canfd::CommandFrames outgoing_frames = command_frames;
  if (mode == TransmitMode::QuickStop) {
    homing_.cancel();
    control_word_mode = ControlWordMode::QuickStop;
  } else if (homing_.is_active()) {
    control_word_mode = homing_.step(rx_frames_, outgoing_frames);
  }

  // Only the control word is added here, and a disabled actuator is held at Shutdown
  // The control word goes out while it changes or a drive has not reached its state yet
  bool control_word_due = false;
  for (std::size_t actuator_index = 0; actuator_index < kActuatorCount; ++actuator_index) {
    const std::uint16_t status = rx_frames_.status_word[actuator_index];
    ControlWordMode actuator_mode = control_word_mode;
    if (mode == TransmitMode::ClearError) {
      actuator_mode = (status & status_word::kFault) ? ControlWordMode::Enable : ControlWordMode::Shutdown;
    }
    if (actuator_disabled_[actuator_index]) actuator_mode = ControlWordMode::Shutdown;
    const std::uint16_t control_word =
        compute_control_word(actuator_mode, status, last_control_word_[actuator_index]);
    outgoing_frames.control_word[actuator_index] = control_word;
    if (control_word != last_control_word_[actuator_index]) control_word_due = true;
    if (!actuator_disabled_[actuator_index] && !control_word_reached(control_word, status)) control_word_due = true;

    // The drive keeps the last position target, so outside CSP it holds the measured position for a switch back
    if (outgoing_frames.mode_of_operation[actuator_index] != canfd::mode_of_operation::kCSP) {
      outgoing_frames.target_position[actuator_index] = rx_frames_.actual_position[actuator_index];
    }
  }
  protocol_.encode(outgoing_frames, tx_frames_);

  // The first call starts the loss count, and only a call that sent every frame due counts as a send
  transmit_tracker_.arm();
  transmit_tracker_.advance();

  // Send order, the first failure ending the cycle
  // With a frame gap only one command frame waits at the adapter at a time. Command ids win arbitration
  // over 0x121, so frames sent back to back hold 0x121 off the bus for their whole length (0.37..0.47 ms),
  // longer than the 0.245 ms the gateway allows before it drops 0x124. One frame holds it at most 0.155 ms.
  // Mode, position, effort, so no target reaches a drive ahead of its mode. The control word, when due, goes last.
  const canfd_frame* order[3] = {&tx_frames_.mode_of_operation, &tx_frames_.target_position,
                                 &tx_frames_.target_effort};
  // The gaps run on a schedule from the first send, so a late send does not push the later frames back
  long due_ns = now_nanoseconds();
  bool all_sent = transport_.send(*order[0]);
  for (std::size_t frame_index = 1; frame_index < 3 && all_sent; ++frame_index) {
    due_ns = wait_for_next_frame(due_ns, *order[frame_index - 1]);
    all_sent = transport_.send(*order[frame_index]);
  }
  if (all_sent && control_word_due) {
    (void)wait_for_next_frame(due_ns, *order[2]);
    all_sent = transport_.send(tx_frames_.control_word);
  }
  if (!all_sent) {
    last_transmit_errno_ = transport_.last_send_errno();
    return false;
  }
  if (control_word_due) last_control_word_ = outgoing_frames.control_word;
  transmit_tracker_.record(std::chrono::duration_cast<std::chrono::nanoseconds>(
                               std::chrono::steady_clock::now().time_since_epoch())
                               .count());
  return true;
}

bool HandComms::is_homing() const noexcept
{
  return homing_.is_active();
}

HomingOutcome HandComms::last_homing_outcome() const noexcept
{
  return homing_.outcome();
}

HomingPhase HandComms::homing_phase() const noexcept
{
  return homing_.current_phase();
}

const std::array<bool, kActuatorCount>& HandComms::last_homing_failed_actuators() const noexcept
{
  return homing_.failed_actuators();
}

HomingPhase HandComms::last_homing_failure_phase() const noexcept
{
  return homing_.failed_phase();
}


}  // namespace aidin_hand2