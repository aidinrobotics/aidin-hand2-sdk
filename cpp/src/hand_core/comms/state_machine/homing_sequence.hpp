#pragma once

#include <array>
#include <cstdint>

#include <aidin_hand2/types/description.hpp>

#include "hand_core/comms/canfd/protocol.hpp"
#include "hand_core/comms/state_machine/cia402.hpp"

namespace aidin_hand2
{

// The six homing steps in order, the names the log shows
enum class HomingPhase {
  // Walk the control word ladder to Operation Enabled on every actuator not disabled
  Enable,

  // Disable Operation in mode 6, so the next step can clear the homing attained bit
  Disable,

  // Enable Operation again and confirm bit12 is 0 on every actuator
  ReEnable,

  // Push to the hard stop in CST, which is where the true origin is
  PushToHardStop,

  // Keep pushing and switch to mode 6, so the next step can raise bit4
  SwitchToHomingMode,

  // Raise bit4 to trigger the drive homing and wait for the bit12 rising edge
  SetHome,
};

// "(<step>/6) <name>", how the log and the E504 message name a phase
[[nodiscard]] constexpr const char* homing_phase_label(HomingPhase phase) noexcept
{
  switch (phase) {
    case HomingPhase::Enable:             return "(1/6) Enable";
    case HomingPhase::Disable:            return "(2/6) Disable";
    case HomingPhase::ReEnable:           return "(3/6) ReEnable";
    case HomingPhase::PushToHardStop:     return "(4/6) PushToHardStop";
    case HomingPhase::SwitchToHomingMode: return "(5/6) SwitchToHomingMode";
    case HomingPhase::SetHome:            return "(6/6) SetHome";
  }
  return "(?/6) Unknown";
}

// Why the sequence ended, InProgress meaning it has not
enum class HomingOutcome {
  InProgress,

  // Every actuator showed the bit12 rising edge with bit13 clear
  Succeeded,

  // A step that waits on the drives ran out of cycles
  EnableTimeout,
  DisableTimeout,
  ReEnableTimeout,

  // A drive reported a homing error in status word bit13
  SetHomeError,

  // Some actuator never attained after the trigger
  SetHomeTimeout,
};

// The failure cause in the words of the log and the E504 message
[[nodiscard]] constexpr const char* homing_failure_reason(HomingOutcome outcome) noexcept
{
  switch (outcome) {
    case HomingOutcome::EnableTimeout:   return "actuators did not reach operation enabled";
    case HomingOutcome::DisableTimeout:  return "actuators did not leave operation enabled";
    case HomingOutcome::ReEnableTimeout: return "actuators did not re-enable with the homing flag cleared";
    case HomingOutcome::SetHomeError:    return "actuators reported a homing error";
    case HomingOutcome::SetHomeTimeout:  return "actuators did not finish setting home";
    case HomingOutcome::InProgress:
    case HomingOutcome::Succeeded:       break;
  }
  return "homing did not complete";
}

// PushToHardStop and SwitchToHomingMode are time based and cannot fail, so the outcome alone names
// the phase
[[nodiscard]] constexpr HomingPhase homing_failure_phase(HomingOutcome outcome) noexcept
{
  switch (outcome) {
    case HomingOutcome::EnableTimeout:   return HomingPhase::Enable;
    case HomingOutcome::DisableTimeout:  return HomingPhase::Disable;
    case HomingOutcome::ReEnableTimeout: return HomingPhase::ReEnable;
    case HomingOutcome::SetHomeError:
    case HomingOutcome::SetHomeTimeout:  return HomingPhase::SetHome;
    case HomingOutcome::InProgress:
    case HomingOutcome::Succeeded:       break;
  }
  return HomingPhase::Enable;
}

// Homing state machine, pure logic with no transport
// HandComms::start_homing() starts it and every RT cycle drives it through step()
//
// Every actuator not disabled takes part and has to reach Operation Enabled within the enable
// window, so a dead motor is left out with HandConfig::disabled_actuators, not by the sequence
//
// Disable and ReEnable run before the push because 0x07 drops the power stage: doing it afterwards
// would let the pressed fingers slip and set the origin away from the hard stop
// The cost is that the mode changes twice while enabled, and both steps run in mode 6, since bit12
// only means homing attained there
//
// step() fills out with this cycle's command and returns the control word mode for the caller
class HomingSequence {
 public:
  // Restarts from Enable and clears the outcome and the latches
  // disabled marks actuators to keep out of every step
  void start(const std::array<bool, kActuatorCount>& disabled = {});

  // Releases a running sequence at once, which is how stop() interrupts homing
  void cancel();

  // Advances one cycle from the last decoded state, returning this cycle's control word mode
  ControlWordMode step(const canfd::StateFrames& rx, canfd::CommandFrames& out);

  [[nodiscard]] bool is_active() const noexcept { return active_; }
  [[nodiscard]] bool succeeded() const noexcept { return outcome_ == HomingOutcome::Succeeded; }
  [[nodiscard]] HomingOutcome outcome() const noexcept { return outcome_; }

  // The phase it is in, or the last one once it has ended
  [[nodiscard]] HomingPhase current_phase() const noexcept { return phase_; }

  // Actuators that caused the failure, all false on success
  [[nodiscard]] const std::array<bool, kActuatorCount>& failed_actuators() const noexcept { return failed_; }

  // Phase the sequence failed in, or the first phase when it did not fail
  [[nodiscard]] HomingPhase failed_phase() const noexcept { return failed_phase_; }

  // Status words seen at that moment
  [[nodiscard]] const std::array<std::uint16_t, kActuatorCount>& failed_status_snapshot() const noexcept
  {
    return failed_status_snapshot_;
  }

  // Positions seen at that moment, for analysing a failure to reach the hard stop
  [[nodiscard]] const std::array<std::int32_t, kActuatorCount>& failed_position_snapshot() const noexcept
  {
    return failed_position_snapshot_;
  }

 private:
  // Moves to the next phase and resets the cycle counter
  void enter_phase(HomingPhase next_phase);

  // Updates attained_, failed_ and outcome_ from the bit12 rising edge, a bit13 error or a timeout
  // Only failures are decided here, the success outcome belongs to the caller
  // Returns true once every actuator taking part has attained
  bool evaluate_homing_trigger(const canfd::StateFrames& rx);

  bool          active_{false};
  HomingPhase   phase_{HomingPhase::Enable};

  // Cycles spent in the current phase
  long          phase_cycle_{0};

  HomingOutcome outcome_{HomingOutcome::InProgress};

  // Takes part, every actuator not disabled at start()
  std::array<bool, kActuatorCount>         present_{};

  // Reached Operation Enabled inside the enable window
  std::array<bool, kActuatorCount>         enabled_seen_{};

  // Saw bit12 at 0 after the trigger, which is homing in progress
  std::array<bool, kActuatorCount>         in_progress_seen_{};

  // Saw the bit12 rising edge with bit13 clear
  std::array<bool, kActuatorCount>         attained_{};

  std::array<bool, kActuatorCount>         failed_{};

  // Recorded when the sequence fails
  HomingPhase                              failed_phase_{HomingPhase::Enable};
  std::array<std::uint16_t, kActuatorCount> failed_status_snapshot_{};
  std::array<std::int32_t, kActuatorCount>  failed_position_snapshot_{};
};

}  // namespace aidin_hand2
