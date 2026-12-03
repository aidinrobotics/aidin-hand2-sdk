#include "hand_core/comms/hand_comms.hpp"

#include <linux/can.h>
// if_nameindex, used to enumerate the CAN interfaces for the "auto" scan
#include <net/if.h>
#include <time.h>

#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include "hand_core/comms/state_machine/cia402.hpp"  // ControlWordMode, compute_control_word
#include "logging/log.hpp"

namespace aidin_hand2
{

namespace
{

// The channel carrying this side's state ids is the one this hand is wired to,
// 0x2xx for the left hand and 0x1xx for the right
constexpr char kAutoInterface[] = "auto";

// read() calls a mean interval window spans, 1 s of the 2 ms loop
constexpr std::uint32_t kLinkWindowCycles = 500;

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

HandComms::HandComms(HandConfig config)
: config_(std::move(config)), protocol_(config_.hand_side)
{
  // Out of range indices are warned about and dropped
  for (const int actuator_index : config_.disabled_actuators) {
    if (actuator_index < 0 || actuator_index >= static_cast<int>(kActuatorCount)) {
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

// Opens each candidate briefly and watches through this side's filter, taking the first
// channel that decodes, and skipping the ones that stay silent or will not open
Status HandComms::discover_interface()
{
  const std::vector<std::string> candidates = list_can_interfaces();
  if (candidates.empty()) {
    return {error_code::kAutoNoInterface, "no CAN interface found for auto-discovery"};
  }
  constexpr int  kObserveIterations       = 15;
  constexpr long kObserveSleepNanoseconds = 10000000L;  // 10 ms × 15 = 150 ms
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
        // A state id from this side can only mean the hand is on this channel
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
  // The kernel passes only this hand's ids
  if (!transport_.set_id_filters(protocol_.rx_filters())) {
    const int filter_errno = errno;
    // Rolls back the partial open, so is_active() stays false
    transport_.close();
    return {error_code::kInterfaceOpenFailed, "CAN interface '" + config_.interface_name +
                                                  "' could not be opened (" +
                                                  std::generic_category().message(filter_errno) + ")"};
  }
  // An active master transmits every 2 ms, so a 150 ms window is enough to notice one
  constexpr int  kProbeIterations       = 15;
  constexpr long kProbeSleepNanoseconds = 10000000L;  // 10 ms × 15 = 150 ms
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
  // So a reconnect does not carry the previous socket's observations into the new session
  rx_frames_ = {};
  quick_stop_seen_high_ = {};
  last_control_word_ = {};
  cycles_since_frame_ = {};
  window_cycles_ = {};
  window_arrivals_ = {};
  mean_interval_cycles_ = {};
  frames_seen_ = 0;
  frames_averaged_ = 0;
  last_receive_anomaly_ = canfd::DecodeResult::Decoded;
  last_transmit_errno_ = 0;
  homing_.cancel();

  // Set once, so encode only has to fill the payload afterwards
  protocol_.init_tx(tx_frames_);
  log_debug(config_.hand_side, "comms ready on " + config_.interface_name +
            ", RX filters and TX headers set, no conflicting master");
  return {};
}

void HandComms::deactivate() noexcept
{
  // Only log when it was actually open, since this is safe to call repeatedly
  const bool was_open = transport_.is_open();
  transport_.close();
  if (was_open) log_debug(config_.hand_side, "CAN socket closed on " + config_.interface_name);
}

bool HandComms::start_homing()
{
  if (!is_active()) {
    return false;
  }
  // write() drives the stages from here, and disabled actuators take no part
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
  // A disabled actuator is held at Shutdown and never receives a quick stop, so counting it
  // would leave the stop unconfirmed forever
  if (actuator_disabled_[actuator_index]) return false;
  // Never seen operating, so it was never enabled and cannot hold torque
  if (!quick_stop_seen_high_[actuator_index]) return false;
  // A faulted drive holds no torque, and its bit5 is undefined
  if (rx_frames_.status_word[actuator_index] & status_word::kFault) return false;
  // bit5 is active low, so 1 means the quick stop has not happened yet
  return (rx_frames_.status_word[actuator_index] & status_word::kQuickStopActive) != 0;
}

bool HandComms::drives_enabled() const noexcept
{
  return status_word::enable_settled(rx_frames_.status_word, rx_frames_.error_code,
                                     actuator_disabled_);
}

bool HandComms::read(HandState& hand_state, ActuatorStatus& actuator_status)
{
  if (!is_active()) {
    return false;
  }
  // Every frame seen so far ages by one call, and an arrival below resets it
  for (std::size_t frame_index = 0; frame_index < canfd::kStateFrameCount; ++frame_index) {
    if (!(frames_seen_ & (1U << frame_index))) continue;
    if (cycles_since_frame_[frame_index] < UINT32_MAX) ++cycles_since_frame_[frame_index];
    ++window_cycles_[frame_index];
  }

  // Drains the RX queue, keeping the latest frame per id
  // Only Decoded counts as an arrival, so the loss timeout still fires on anything else, and
  // another master's command is kept for the event detail
  canfd_frame received_frame{};
  while (transport_.recv(received_frame)) {
    canfd::StateFrame frame{};
    const canfd::DecodeResult decode_result = protocol_.decode(received_frame, rx_frames_, frame);
    if (decode_result == canfd::DecodeResult::Decoded) {
      record_arrival(frame);
    } else if (decode_result == canfd::DecodeResult::ConflictingCommand) {
      last_receive_anomaly_ = decode_result;
    }
  }
  // Records which actuators have been seen with bit5 high
  for (std::size_t actuator_index = 0; actuator_index < kActuatorCount; ++actuator_index) {
    if (rx_frames_.status_word[actuator_index] & status_word::kQuickStopActive) quick_stop_seen_high_[actuator_index] = true;
  }
  protocol_.frames_to_hand_state(rx_frames_, hand_state);
  protocol_.frames_to_actuator_status(rx_frames_, actuator_status);
  // A disabled actuator is never enabled, so its status word must not reach the logs
  for (std::size_t actuator_index = 0; actuator_index < kActuatorCount; ++actuator_index) {
    if (!actuator_disabled_[actuator_index]) continue;
    actuator_status.error_code[actuator_index] = ActuatorErrorCode::None;
    actuator_status.enabled[actuator_index]    = false;
  }
  return true;
}

std::uint16_t HandComms::frames_lost(std::uint32_t loss_cycles) const noexcept
{
  std::uint16_t lost = 0;
  for (std::size_t frame_index = 0; frame_index < canfd::kStateFrameCount; ++frame_index) {
    const auto bit = static_cast<std::uint16_t>(1U << frame_index);
    if ((frames_seen_ & bit) && cycles_since_frame_[frame_index] > loss_cycles) lost |= bit;
  }
  return lost;
}

void HandComms::fill_link_health(LinkHealth& link, std::uint32_t loss_cycles, float cycle_ms) const noexcept
{
  // canfd::StateFrame order
  float* const fields[canfd::kStateFrameCount] = {
      &link.position, &link.velocity, &link.current, &link.status_word,
      &link.thumb, &link.index, &link.middle, &link.ring, &link.baby,
      &link.palm1_upper, &link.palm1_lower, &link.palm2};
  const std::uint16_t lost = frames_lost(loss_cycles);
  for (std::size_t frame_index = 0; frame_index < canfd::kStateFrameCount; ++frame_index) {
    const auto bit = static_cast<std::uint16_t>(1U << frame_index);
    if (!(frames_seen_ & bit)) {
      *fields[frame_index] = 0.0F;
    } else if (lost & bit) {
      *fields[frame_index] = -1.0F;
    } else if (mean_interval_cycles_[frame_index] > 0.0F) {
      *fields[frame_index] = mean_interval_cycles_[frame_index] * cycle_ms;
    } else {
      // One arrival so far, so the gap since it is all there is to show
      *fields[frame_index] = static_cast<float>(cycles_since_frame_[frame_index] + 1) * cycle_ms;
    }
  }
}

void HandComms::record_arrival(canfd::StateFrame frame) noexcept
{
  const auto frame_index = static_cast<std::size_t>(frame);
  const auto bit = static_cast<std::uint16_t>(1U << frame_index);
  cycles_since_frame_[frame_index] = 0;
  if (!(frames_seen_ & bit)) {
    frames_seen_ |= bit;
    window_cycles_[frame_index]   = 0;
    window_arrivals_[frame_index] = 0;
    return;
  }
  ++window_arrivals_[frame_index];

  // The first window reports as it fills, the later ones once they close
  const bool closed = window_cycles_[frame_index] >= kLinkWindowCycles;
  if (window_cycles_[frame_index] > 0 && (closed || !(frames_averaged_ & bit))) {
    mean_interval_cycles_[frame_index] =
        static_cast<float>(window_cycles_[frame_index]) / static_cast<float>(window_arrivals_[frame_index]);
  }
  if (closed) {
    frames_averaged_ |= bit;
    window_cycles_[frame_index]   = 0;
    window_arrivals_[frame_index] = 0;
  }
}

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

  // Only the control word is added here, and a disabled actuator is held at Shutdown so its
  // drive never powers up and never reports a Hall error
  // ClearError runs the ladder only where the fault bit is set, so no healthy drive is enabled
  for (std::size_t actuator_index = 0; actuator_index < kActuatorCount; ++actuator_index) {
    ControlWordMode actuator_mode = control_word_mode;
    if (mode == TransmitMode::ClearError) {
      actuator_mode = (rx_frames_.status_word[actuator_index] & status_word::kFault)
                          ? ControlWordMode::Enable
                          : ControlWordMode::Shutdown;
    }
    if (actuator_disabled_[actuator_index]) actuator_mode = ControlWordMode::Shutdown;
    const std::uint16_t control_word = compute_control_word(
        actuator_mode, rx_frames_.status_word[actuator_index], last_control_word_[actuator_index]);
    outgoing_frames.control_word[actuator_index] = control_word;
    last_control_word_[actuator_index]           = control_word;
  }
  protocol_.encode(outgoing_frames, tx_frames_);
  // The gen2 order: mode, homing, position, effort, control word
  bool all_sent = true;
  all_sent &= transport_.send(tx_frames_.mode_of_operation);
  all_sent &= transport_.send(tx_frames_.homing_method);
  all_sent &= transport_.send(tx_frames_.target_position);
  all_sent &= transport_.send(tx_frames_.target_effort);
  all_sent &= transport_.send(tx_frames_.control_word);
  if (!all_sent) {
    last_transmit_errno_ = transport_.last_send_errno();
    return false;
  }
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

const char* HandComms::last_homing_failure_stage() const noexcept
{
  return homing_.failed_stage_name();
}

const std::array<std::uint16_t, kActuatorCount>& HandComms::last_homing_status_snapshot() const noexcept
{
  return homing_.failed_status_snapshot();
}

const std::array<std::int32_t, kActuatorCount>& HandComms::last_homing_position_snapshot() const noexcept
{
  return homing_.failed_position_snapshot();
}


}  // namespace aidin_hand2