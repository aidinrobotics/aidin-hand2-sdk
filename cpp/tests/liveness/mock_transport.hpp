#pragma once

// Link-time seam control for the fake canfd::Transport (mock_transport.cpp).
//
// The liveness test links mock_transport.cpp INSTEAD of the real
// comms/canfd/transport.cpp, so the very same class aidin_hand2::canfd::Transport
// is provided by a hardware-free implementation. This header lets the test pick
// which failure the fake simulates BEFORE it drives connect().
//
// This header is test-only — production code never includes it and never knows
// the seam exists (no virtuals, RT hot path unchanged).

namespace aidin_hand2::mock
{

enum class Mode {
  // (i) all 12 state and tactile frames of both sides arrive every drain (so
  //     connect()/run() succeed and observation is live), but statusword bit5
  //     (kQuickStopActive, active-LOW) stays HIGH forever, so the drives never
  //     report quick-stop-attained. This forces the stop-confirmation window to
  //     expire so stop()/close() must unblock on their OWN bounded timeout rather
  //     than on a confirmation that never comes.
  FramesNoQuickStop,
  // (ii) plain silence — open() succeeds but recv() never yields a frame, so
  //      connect() must give up on its own first-frame timeout (bounded).
  Silence,
  // (iii) 16 drives that follow the control word through the CiA402 states, on the
  //       left hand ids, with all 12 state and tactile frames every drain. Every
  //       drive starts in Switch On Disabled.
  Drives,
};

// Set the fake's behavior. Call before connect(). Process-global; scenarios in
// the liveness test run sequentially (one live transport at a time).
void set_mode(Mode mode) noexcept;
Mode get_mode() noexcept;

// Drives mode: false keeps every drive in Switch On Disabled whatever it is sent,
// so an enable never settles. set_mode() turns it back to true.
void set_drives_enable(bool enable) noexcept;

// Whether a control word frame carrying quick stop (0x0002) was sent since the
// last set_mode().
bool quick_stop_sent() noexcept;

// Which of the 12 state frames are sent, bit i being canfd::StateFrame i. All of
// them after set_mode().
void set_frames(unsigned mask) noexcept;

// Actuators whose status word slot stays 0, which with the other slots left at 0
// is an actuator that never reported. None after set_mode().
void set_silent_actuators(unsigned mask) noexcept;

// Actuators that report this error code, 0 = none. None after set_mode().
void set_error_code(unsigned mask, unsigned code) noexcept;

}  // namespace aidin_hand2::mock
