#pragma once

// Controls of the fake canfd::Transport in mock_transport.cpp

#include <cstddef>
#include <cstdint>

namespace aidin_hand2::mock
{

enum class Mode {
  // Frames of both sides each drain, with no quick stop ever confirmed
  FramesNoQuickStop,
  // open() succeeds and recv() never yields a frame
  Silence,
  // Left hand frames from drives obeying the control word, from Switch On Disabled
  Drives,
};

// Call before connect()
// Process-wide, one live transport at a time
void set_mode(Mode mode) noexcept;
Mode get_mode() noexcept;

// Drives mode: false drops every drive to Switch On Disabled and holds it there, true after set_mode()
void set_drives_enable(bool enable) noexcept;

// Whether a quick stop control word went out since the last set_mode()
bool quick_stop_sent() noexcept;

// State frames sent, bit i is canfd::StateFrame i, all after set_mode()
void set_frames(unsigned mask) noexcept;

// Actuators whose status word stays 0 as if never reported, none after set_mode()
void set_silent_actuators(unsigned mask) noexcept;

// Actuators in mask report code, cleared by set_mode()
void set_error_code(unsigned mask, unsigned code) noexcept;

// A frame with this CAN id ends every drain, as another master's command would, 0 = none
// 0 after set_mode()
void set_foreign_command(unsigned can_id) noexcept;

// Every send() fails with this errno, as a full TX queue would, 0 = every send accepted
// 0 after set_mode()
void set_send_errno(int err) noexcept;

// send() calls with this CAN id since set_mode(), failed ones included
unsigned send_attempts(unsigned can_id) noexcept;

// Every accepted send() busy-waits this long before it returns, 0 after set_mode()
void set_send_busy_ns(std::int64_t busy_ns) noexcept;

// Shortest time from the start of a left mode frame send to the end of the next left effort frame send
// since the last call or set_mode(), 0 = none seen
std::int64_t take_shortest_command_span_ns() noexcept;

// Encoder count every actuator reports, 0 after set_mode()
void set_position_count(std::int32_t count) noexcept;

// Target position of this actuator in the last accepted left position frame
std::int32_t last_target_position(std::size_t actuator_index) noexcept;

}  // namespace aidin_hand2::mock
