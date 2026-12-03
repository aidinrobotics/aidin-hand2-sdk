#include "hand_core/comms/state_machine/homing_sequence.hpp"

#include <cstddef>
#include <cstdint>

#include "hand_core/comms/state_machine/cia402.hpp"

namespace aidin_hand2
{

namespace
{

// Sequence parameters, confirmed on hardware
// Percent of rated current, 1000 being 100%
constexpr std::int16_t kPushEffort = -800;
constexpr std::int16_t kMaxEffort  = 1000;
// PushToHardStop ends on a fixed duration rather than a velocity test, which the small vibration
// at the settling point would make unrepeatable
constexpr int          kPushCycles   = 2000;
constexpr int          kSwitchCycles = 1000;

// Tail of SwitchToHomingMode spent in mode 6, so SetHome can raise bit4
constexpr int          kEdgeCycles   = 1000;
// Timeouts, which only lengthen the wait on failure
constexpr int          kEnableTimeoutCycles  = 2000;  // 4s @500Hz
constexpr int          kClearTimeoutCycles   = 2000;  // 4s @500Hz, Disable and ReEnable
constexpr int          kSetHomeTimeoutCycles = 2000;  // 4s @500Hz

using ActuatorMask = std::array<bool, kActuatorCount>;

bool any_present(const ActuatorMask& present)
{
  for (bool p : present) if (p) return true;
  return false;
}

// Actuators not taking part get effort 0, so nothing pushes a motor that is left out
// The control word is filled in afterwards by the caller
void fill_homing_command(canfd::CommandFrames& frames, const ActuatorMask& present,
                         std::int8_t mode_of_operation, std::int16_t target_effort)
{
  for (std::size_t actuator_index = 0; actuator_index < kActuatorCount; ++actuator_index) {
    frames.mode_of_operation[actuator_index] = mode_of_operation;
    frames.target_effort[actuator_index]     = present[actuator_index] ? target_effort : 0;
    frames.target_position[actuator_index]   = 0;
    frames.max_effort[actuator_index]        = kMaxEffort;
    frames.homing_method[actuator_index]     = 0;
  }
}


// Every all_ and no_ test below counts the actuators taking part only
bool all_present_operation_enabled(const canfd::StateFrames& received_frames, const ActuatorMask& present)
{
  for (std::size_t actuator_index = 0; actuator_index < kActuatorCount; ++actuator_index) {
    if (!present[actuator_index]) continue;
    if (!(received_frames.status_word[actuator_index] & status_word::kOperationEnabled)) return false;
  }
  return true;
}

// Whether every actuator taking part has left Operation Enabled for Switched On
bool no_present_operation_enabled(const canfd::StateFrames& received_frames, const ActuatorMask& present)
{
  for (std::size_t actuator_index = 0; actuator_index < kActuatorCount; ++actuator_index) {
    if (!present[actuator_index]) continue;
    if (received_frames.status_word[actuator_index] & status_word::kOperationEnabled) return false;
  }
  return true;
}

// Whether bit12 has been cleared on every actuator taking part, giving a known 0 baseline
bool all_present_homing_attained_clear(const canfd::StateFrames& received_frames, const ActuatorMask& present)
{
  for (std::size_t actuator_index = 0; actuator_index < kActuatorCount; ++actuator_index) {
    if (!present[actuator_index]) continue;
    if (received_frames.status_word[actuator_index] & status_word::kHomingAttained) return false;
  }
  return true;
}

}  // namespace

void HomingSequence::start(const std::array<bool, kActuatorCount>& disabled)
{
  active_  = true;
  outcome_ = HomingOutcome::InProgress;
  for (std::size_t i = 0; i < kActuatorCount; ++i) present_[i] = !disabled[i];
  enabled_seen_.fill(false);
  in_progress_seen_.fill(false);
  attained_.fill(false);
  failed_.fill(false);
  failed_phase_ = HomingPhase::Enable;
  enter_phase(HomingPhase::Enable);
}

void HomingSequence::cancel()
{
  // outcome_ stays InProgress, so succeeded() reports it as unfinished
  active_ = false;
}

void HomingSequence::enter_phase(HomingPhase next_phase)
{
  phase_       = next_phase;
  phase_cycle_ = 0;
}

ControlWordMode HomingSequence::step(const canfd::StateFrames& rx, canfd::CommandFrames& out)
{
  ControlWordMode control_word_mode = ControlWordMode::Enable;
  ++phase_cycle_;
  // Kept to tell whether this cycle ended the sequence, and in which phase
  const bool was_active = active_;
  const HomingPhase entry_phase = phase_;
  switch (phase_) {
    case HomingPhase::Enable:
      // Each cycle latches whoever reached Operation Enabled, and every actuator taking part has to
      // be latched before the window closes
      fill_homing_command(out, present_, canfd::mode_of_operation::kCST, 0);
      {
        bool all_latched = true;
        for (std::size_t i = 0; i < kActuatorCount; ++i) {
          if (!present_[i]) continue;
          if (rx.status_word[i] & status_word::kOperationEnabled) enabled_seen_[i] = true;
          if (!enabled_seen_[i]) all_latched = false;
        }
        // any_present also rules out an all-disabled mask, which must still time out
        if (all_latched && any_present(present_)) {
          enter_phase(HomingPhase::Disable);
        } else if (phase_cycle_ >= kEnableTimeoutCycles) {
          for (std::size_t i = 0; i < kActuatorCount; ++i) failed_[i] = present_[i] && !enabled_seen_[i];
          outcome_ = HomingOutcome::EnableTimeout;
          active_  = false;
        }
      }
      break;

    case HomingPhase::Disable:
      fill_homing_command(out, present_, canfd::mode_of_operation::kHoming, 0);
      control_word_mode = ControlWordMode::SwitchOn;
      if (no_present_operation_enabled(rx, present_)) {
        enter_phase(HomingPhase::ReEnable);
      } else if (phase_cycle_ >= kClearTimeoutCycles) {
        for (std::size_t i = 0; i < kActuatorCount; ++i)
          failed_[i] = present_[i] && (rx.status_word[i] & status_word::kOperationEnabled) != 0;
        outcome_ = HomingOutcome::DisableTimeout;
        active_  = false;
      }
      break;

    case HomingPhase::ReEnable:
      // Re-entering Operation Enabled clears bit12
      // Only valid in mode 6, since that is where bit12 means homing attained
      fill_homing_command(out, present_, canfd::mode_of_operation::kHoming, 0);
      control_word_mode = ControlWordMode::Enable;
      if (all_present_operation_enabled(rx, present_) && all_present_homing_attained_clear(rx, present_)) {
        enter_phase(HomingPhase::PushToHardStop);
      } else if (phase_cycle_ >= kClearTimeoutCycles) {
        for (std::size_t i = 0; i < kActuatorCount; ++i)
          failed_[i] = present_[i] && (!(rx.status_word[i] & status_word::kOperationEnabled) ||
                        (rx.status_word[i] & status_word::kHomingAttained));
        outcome_ = HomingOutcome::ReEnableTimeout;
        active_  = false;
      }
      break;

    case HomingPhase::PushToHardStop:
      fill_homing_command(out, present_, canfd::mode_of_operation::kCST, kPushEffort);
      if (phase_cycle_ >= kPushCycles) {
        enter_phase(HomingPhase::SwitchToHomingMode);
      }
      break;

    case HomingPhase::SwitchToHomingMode:
      // Holds the push so nothing slips off the hard stop, switching to mode 6 for the tail
      fill_homing_command(
        out, present_,
        (phase_cycle_ > kSwitchCycles - kEdgeCycles) ? canfd::mode_of_operation::kHoming
                                                     : canfd::mode_of_operation::kCST,
        kPushEffort);
      control_word_mode = ControlWordMode::Enable;
      if (phase_cycle_ >= kSwitchCycles) {
        enter_phase(HomingPhase::SetHome);
      }
      break;

    case HomingPhase::SetHome:
      // Completion means the drive origin, the SDK's count 0, is the hard stop
      fill_homing_command(out, present_, canfd::mode_of_operation::kHoming, kPushEffort);
      control_word_mode = ControlWordMode::Homing;
      if (evaluate_homing_trigger(rx)) {
        outcome_ = HomingOutcome::Succeeded;
        active_  = false;
      }
      break;
  }
  // Snapshot the phase and the observed values when this cycle ends in a failure
  if (was_active && !active_ && outcome_ != HomingOutcome::Succeeded) {
    failed_phase_ = entry_phase;
    for (std::size_t i = 0; i < kActuatorCount; ++i) {
      failed_status_snapshot_[i]   = rx.status_word[i];
      failed_position_snapshot_[i] = rx.actual_position[i];
    }
  }
  return control_word_mode;
}

// Only updates state, the command and the mode change belong to the caller
bool HomingSequence::evaluate_homing_trigger(const canfd::StateFrames& rx)
{
  bool any_error = false;
  bool all_attained = true;
  for (std::size_t i = 0; i < kActuatorCount; ++i) {
    if (!present_[i]) continue;
    const std::uint16_t status = rx.status_word[i];
    if (status & status_word::kHomingError) {
      failed_[i] = true;
      any_error   = true;
    }
    if (!(status & status_word::kHomingAttained)) {
      // bit12 is 0, so homing is running
      in_progress_seen_[i] = true;
    } else if (in_progress_seen_[i] && !(status & status_word::kHomingError)) {
      // The rising edge completes it
      attained_[i] = true;
    }
    if (!attained_[i]) all_attained = false;
  }
  if (any_error) {
    outcome_ = HomingOutcome::SetHomeError;
    active_  = false;
    return false;
  }
  if (phase_cycle_ >= kSetHomeTimeoutCycles && !all_attained) {
    for (std::size_t i = 0; i < kActuatorCount; ++i)
      if (present_[i] && !attained_[i]) failed_[i] = true;
    outcome_ = HomingOutcome::SetHomeTimeout;
    active_  = false;
    return false;
  }
  return all_attained;
}

}  // namespace aidin_hand2
