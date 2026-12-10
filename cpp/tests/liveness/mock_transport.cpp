// Fake canfd::Transport, linked in place of comms/canfd/transport.cpp
// Defines only the method bodies, the mock state living in file-scope globals

#include "hand_core/comms/canfd/transport.hpp"

#include <linux/can.h>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <ctime>

#include "hand_core/comms/canfd/protocol.hpp"          // frame layout constants / IDs (reused)
#include <aidin_hand2/types/error_codes.hpp>
#include "hand_core/comms/state_machine/cia402.hpp"  // status_word::kQuickStopActive
#include "tests/liveness/mock_transport.hpp"

namespace aidin_hand2::mock
{

namespace
{
std::atomic<int> g_mode{static_cast<int>(Mode::FramesNoQuickStop)};

// Set by send() when a control word frame carries a quick stop in its first slot
std::atomic<bool> g_quick_stop_sent{false};

// FramesNoQuickStop status word: Operation Enabled, quick stop never confirmed
constexpr std::uint16_t kAliveStatusWord = 0x0027;  // == kOperationEnabledBits | kQuickStopActive

// The 12 state frame ids of the left hand, then the right, Drives using the left only
// The frames of the side not configured decode as Unknown
constexpr std::array<std::uint32_t, 24> kStateIds = {
    0x221, 0x222, 0x223, 0x224, 0x231, 0x232, 0x233, 0x234, 0x235, 0x236, 0x237, 0x238,
    0x121, 0x122, 0x123, 0x124, 0x131, 0x132, 0x133, 0x134, 0x135, 0x136, 0x137, 0x138};

// Index of the position and status word frames within each side's 12
constexpr std::size_t kPositionFrame   = 0;
constexpr std::size_t kStatusWordFrame = 3;

// Position in the table, recv() returning false once a drain has walked it
std::atomic<std::size_t> g_next_frame{0};

std::atomic<unsigned> g_frames{0x0FFF};
std::atomic<unsigned> g_silent_actuators{0};
std::atomic<unsigned> g_error_actuators{0};
std::atomic<unsigned> g_error_code{0};

// The CAN id set_foreign_command() names, and whether this drain has yielded it
std::atomic<unsigned> g_foreign_command{0};
std::atomic<bool> g_foreign_yielded{false};

// The errno set_send_errno() names, 0 = sends accepted
std::atomic<int> g_send_errno{0};

// send() calls per standard CAN id
std::array<std::atomic<unsigned>, CAN_SFF_MASK + 1> g_send_attempts{};

// The wait set_send_busy_ns() names, the start of the last left mode frame send, 0 = none pending,
// and the shortest span to the end of an effort frame send, 0 = none
std::atomic<std::int64_t> g_send_busy_ns{0};
std::atomic<std::int64_t> g_mode_frame_start_ns{0};
std::atomic<std::int64_t> g_shortest_command_span_ns{0};

std::int64_t monotonic_ns() noexcept
{
  timespec now{};
  clock_gettime(CLOCK_MONOTONIC, &now);
  return static_cast<std::int64_t>(now.tv_sec) * 1000000000LL + now.tv_nsec;
}

// The count set_position_count() names, and the left position targets last accepted
std::atomic<std::int32_t> g_position_count{0};
std::array<std::atomic<std::int32_t>, kActuatorCount> g_target_position{};

// -------------------------------- Drives mode -------------------------------

// CiA402 status words the drive model moves between
constexpr std::uint16_t kSwitchOnDisabled = 0x0040;
constexpr std::uint16_t kReadyToSwitchOn  = 0x0021;
constexpr std::uint16_t kSwitchedOn       = 0x0023;
constexpr std::uint16_t kOperationEnabled = 0x0027;
constexpr std::uint16_t kQuickStopActive  = 0x0007;

std::array<std::atomic<std::uint16_t>, kActuatorCount> g_drive_status{};
std::atomic<bool> g_drives_enable{true};

void reset_drives() noexcept
{
  for (auto& status : g_drive_status) status.store(kSwitchOnDisabled, std::memory_order_relaxed);
  g_drives_enable.store(true, std::memory_order_relaxed);
}

// One control word applied to one drive, the transitions the SDK's ladder walks
std::uint16_t next_drive_status(std::uint16_t status, std::uint16_t control_word) noexcept
{
  if (!g_drives_enable.load(std::memory_order_relaxed)) return kSwitchOnDisabled;
  switch (control_word) {
    case 0x0002:  // quick stop: Quick Stop Active until the next drain ends, then Switch On Disabled
      if (status == kOperationEnabled) return kQuickStopActive;
      return kSwitchOnDisabled;
    case 0x0006:  // shutdown
      return kReadyToSwitchOn;
    case 0x0007:  // switch on, or disable operation from Operation Enabled
      return (status == kReadyToSwitchOn || status == kOperationEnabled) ? kSwitchedOn : status;
    case 0x000F:  // enable operation
    case 0x001F:  // enable operation with the homing start bit, which never completes here
      return (status == kSwitchedOn || status == kOperationEnabled) ? kOperationEnabled : status;
    default:
      return status;
  }
}

// A drive leaves Quick Stop Active by itself once its stop ramp ends, here at the end of a drain
void finish_quick_stops() noexcept
{
  for (auto& status : g_drive_status) {
    if (status.load(std::memory_order_relaxed) == kQuickStopActive) {
      status.store(kSwitchOnDisabled, std::memory_order_relaxed);
    }
  }
}

// All zero except the positions, the status words and the error codes set_error_code() names
// A silent actuator's status word stays 0
void fill_state_frame(canfd_frame& frame, std::size_t table_index) noexcept
{
  std::memset(&frame, 0, sizeof(frame));
  frame.can_id = kStateIds[table_index];
  frame.len = 64;
  if (table_index % 12 == kPositionFrame) {
    const std::int32_t count = g_position_count.load(std::memory_order_relaxed);
    for (std::size_t i = 0; i < kActuatorCount; ++i) std::memcpy(frame.data + i * 4, &count, sizeof(count));
    return;
  }
  if (table_index % 12 != kStatusWordFrame) return;
  const bool drives = get_mode() == Mode::Drives;
  const unsigned silent = g_silent_actuators.load(std::memory_order_relaxed);
  const unsigned errors = g_error_actuators.load(std::memory_order_relaxed);
  const auto code = static_cast<std::uint16_t>(g_error_code.load(std::memory_order_relaxed));
  for (std::size_t i = 0; i < kActuatorCount; ++i) {
    std::uint16_t sw = drives ? g_drive_status[i].load(std::memory_order_relaxed) : kAliveStatusWord;
    if (silent & (1u << i)) sw = 0;
    std::memcpy(frame.data + i * 2, &sw, sizeof(sw));
    if (errors & (1u << i)) std::memcpy(frame.data + 32 + i * 2, &code, sizeof(code));
  }
}
}  // namespace

void set_mode(Mode mode) noexcept
{
  g_mode.store(static_cast<int>(mode), std::memory_order_relaxed);
  g_next_frame.store(0, std::memory_order_relaxed);
  g_quick_stop_sent.store(false, std::memory_order_relaxed);
  g_frames.store(0x0FFF, std::memory_order_relaxed);
  g_silent_actuators.store(0, std::memory_order_relaxed);
  g_error_actuators.store(0, std::memory_order_relaxed);
  g_error_code.store(0, std::memory_order_relaxed);
  g_foreign_command.store(0, std::memory_order_relaxed);
  g_foreign_yielded.store(false, std::memory_order_relaxed);
  g_send_errno.store(0, std::memory_order_relaxed);
  for (auto& attempts : g_send_attempts) attempts.store(0, std::memory_order_relaxed);
  g_send_busy_ns.store(0, std::memory_order_relaxed);
  g_mode_frame_start_ns.store(0, std::memory_order_relaxed);
  g_shortest_command_span_ns.store(0, std::memory_order_relaxed);
  g_position_count.store(0, std::memory_order_relaxed);
  for (auto& target : g_target_position) target.store(0, std::memory_order_relaxed);
  reset_drives();
}

unsigned send_attempts(unsigned can_id) noexcept
{
  return g_send_attempts[can_id & CAN_SFF_MASK].load(std::memory_order_relaxed);
}

void set_send_busy_ns(std::int64_t busy_ns) noexcept
{
  g_send_busy_ns.store(busy_ns, std::memory_order_relaxed);
}

std::int64_t take_shortest_command_span_ns() noexcept
{
  g_mode_frame_start_ns.store(0, std::memory_order_relaxed);
  return g_shortest_command_span_ns.exchange(0, std::memory_order_relaxed);
}

void set_position_count(std::int32_t count) noexcept
{
  g_position_count.store(count, std::memory_order_relaxed);
}

std::int32_t last_target_position(std::size_t actuator_index) noexcept
{
  return g_target_position[actuator_index].load(std::memory_order_relaxed);
}

void set_foreign_command(unsigned can_id) noexcept
{
  g_foreign_command.store(can_id, std::memory_order_relaxed);
}

void set_send_errno(int err) noexcept
{
  g_send_errno.store(err, std::memory_order_relaxed);
}

void set_error_code(unsigned mask, unsigned code) noexcept
{
  g_error_code.store(code, std::memory_order_relaxed);
  g_error_actuators.store(mask, std::memory_order_relaxed);
}

void set_frames(unsigned mask) noexcept
{
  g_frames.store(mask, std::memory_order_relaxed);
}

void set_silent_actuators(unsigned mask) noexcept
{
  g_silent_actuators.store(mask, std::memory_order_relaxed);
}

Mode get_mode() noexcept
{
  return static_cast<Mode>(g_mode.load(std::memory_order_relaxed));
}

void set_drives_enable(bool enable) noexcept
{
  g_drives_enable.store(enable, std::memory_order_relaxed);
  if (enable) return;
  // A drive losing its enable drops out by itself, with no control word
  for (auto& status : g_drive_status) status.store(kSwitchOnDisabled, std::memory_order_relaxed);
}

bool quick_stop_sent() noexcept
{
  return g_quick_stop_sent.load(std::memory_order_relaxed);
}

}  // namespace aidin_hand2::mock

namespace aidin_hand2::canfd
{

Transport::~Transport()
{
  close();
}

// Always succeeds, with no socket
Status Transport::open(const std::string& /*interface*/)
{
  if (fd_ >= 0) {
    return {error_code::kInternalError, "mock transport already open"};
  }
  fd_ = 1;  // any non-negative value makes is_open() true
  last_send_errno_ = 0;
  return {};  // ok
}

void Transport::close()
{
  fd_ = -1;  // idempotent
}

// Silence yields no frame
// The other modes yield the frames set_frames() picks, each once per drain, then the foreign command
bool Transport::recv(canfd_frame& frame)
{
  if (fd_ < 0) {
    return false;
  }
  if (mock::get_mode() == mock::Mode::Silence) {
    return false;
  }
  const std::size_t count = mock::get_mode() == mock::Mode::Drives ? 12 : mock::kStateIds.size();
  const unsigned frames = mock::g_frames.load(std::memory_order_relaxed);
  std::size_t next = mock::g_next_frame.load(std::memory_order_relaxed);
  while (next < count && !(frames & (1u << (next % 12)))) ++next;
  if (next >= count) {
    const unsigned foreign = mock::g_foreign_command.load(std::memory_order_relaxed);
    if (foreign != 0 && !mock::g_foreign_yielded.exchange(true, std::memory_order_relaxed)) {
      std::memset(&frame, 0, sizeof(frame));
      frame.can_id = foreign;
      frame.len = 32;
      return true;
    }
    mock::g_foreign_yielded.store(false, std::memory_order_relaxed);
    mock::g_next_frame.store(0, std::memory_order_relaxed);  // end this drain
    if (mock::get_mode() == mock::Mode::Drives) mock::finish_quick_stops();
    return false;
  }
  mock::fill_state_frame(frame, next);
  mock::g_next_frame.store(next + 1, std::memory_order_relaxed);
  return true;
}

// The receive time is the drain time, one frame of each id per control cycle
bool Transport::recv(canfd_frame& frame, std::int64_t& received_ns)
{
  if (!recv(frame)) return false;
  timespec now{};
  ::clock_gettime(CLOCK_REALTIME, &now);
  received_ns = static_cast<std::int64_t>(now.tv_sec) * 1000000000LL + now.tv_nsec;
  return true;
}

bool Transport::recv(canfd_frame& frame, std::int64_t& received_ns, std::int64_t& hardware_ns)
{
  hardware_ns = 0;
  return recv(frame, received_ns);
}

// Every frame is accepted unless set_send_errno() names an errno
// A left control word moves the drives in Drives mode
bool Transport::send(const canfd_frame& frame)
{
  if (fd_ < 0) {
    return false;
  }
  mock::g_send_attempts[frame.can_id & CAN_SFF_MASK].fetch_add(1, std::memory_order_relaxed);
  if (const int err = mock::g_send_errno.load(std::memory_order_relaxed); err != 0) {
    last_send_errno_ = err;
    return false;
  }
  const std::int64_t start_ns = mock::monotonic_ns();
  if (const std::int64_t busy_ns = mock::g_send_busy_ns.load(std::memory_order_relaxed); busy_ns > 0) {
    while (mock::monotonic_ns() - start_ns < busy_ns) {
    }
  }
  if (frame.can_id == 0x214u) {
    mock::g_mode_frame_start_ns.store(start_ns, std::memory_order_relaxed);
  }
  if (frame.can_id == 0x212u) {
    const std::int64_t mode_start_ns = mock::g_mode_frame_start_ns.exchange(0, std::memory_order_relaxed);
    const std::int64_t span_ns = mode_start_ns == 0 ? 0 : mock::monotonic_ns() - mode_start_ns;
    const std::int64_t shortest_ns = mock::g_shortest_command_span_ns.load(std::memory_order_relaxed);
    if (span_ns > 0 && (shortest_ns == 0 || span_ns < shortest_ns)) {
      mock::g_shortest_command_span_ns.store(span_ns, std::memory_order_relaxed);
    }
  }
  const bool control_word = frame.can_id == 0x213u || frame.can_id == 0x113u;
  if (control_word && frame.data[0] == 0x02 && frame.data[1] == 0x00) {
    mock::g_quick_stop_sent.store(true, std::memory_order_relaxed);
  }
  if (frame.can_id == 0x211u) {
    for (std::size_t i = 0; i < kActuatorCount; ++i) {
      std::int32_t target = 0;
      std::memcpy(&target, frame.data + i * 4, sizeof(target));
      mock::g_target_position[i].store(target, std::memory_order_relaxed);
    }
  }
  if (frame.can_id == 0x213u && mock::get_mode() == mock::Mode::Drives) {
    for (std::size_t i = 0; i < kActuatorCount; ++i) {
      std::uint16_t word = 0;
      std::memcpy(&word, frame.data + i * 2, sizeof(word));
      auto& status = mock::g_drive_status[i];
      status.store(mock::next_drive_status(status.load(std::memory_order_relaxed), word),
                   std::memory_order_relaxed);
    }
  }
  last_send_errno_ = 0;
  return true;
}

bool Transport::set_id_filters(const std::vector<can_filter>& /*filters*/)
{
  return fd_ >= 0;
}

Status Transport::open_failure(const std::string& interface, int /*err*/)
{
  // Unreachable, open() never fails
  return {error_code::kInterfaceOpenFailed, "mock transport open failed: " + interface};
}

}  // namespace aidin_hand2::canfd
