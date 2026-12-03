// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <cstdint>

#include <aidin_hand2/types/command.hpp>
#include <aidin_hand2/types/description.hpp>

namespace aidin_hand2
{

// -------------------------------- Lifecycle ---------------------------------

// Connected observes with nothing sent and no torque, Running is under control
// stop() returns to Connected once the actuators confirm the quick stop
// Faulted is a stop the SDK made on an error, left through clear_fault() or disconnect()
enum class HandLifecycle {
  Disconnected = 0,
  Connected    = 1,
  Running      = 2,
  Faulted      = 3,
};

// HandLifecycle name for logs
[[nodiscard]] constexpr const char* to_string(HandLifecycle lifecycle) noexcept
{
  switch (lifecycle) {
    case HandLifecycle::Disconnected: return "Disconnected";
    case HandLifecycle::Connected: return "Connected";
    case HandLifecycle::Running: return "Running";
    case HandLifecycle::Faulted: return "Faulted";
  }
  return "Unknown";
}

// ---------------------------------- Homing ----------------------------------

enum class HomingState {
  NotRun     = 0,
  Succeeded  = 1,
  InProgress = 2,
  Failed     = 3,
};

// HomingState name for logs
[[nodiscard]] constexpr const char* to_string(HomingState state) noexcept
{
  switch (state) {
    case HomingState::NotRun: return "NotRun";
    case HomingState::Succeeded: return "Succeeded";
    case HomingState::InProgress: return "InProgress";
    case HomingState::Failed: return "Failed";
  }
  return "Unknown";
}

// ------------------------------- Observation --------------------------------

// Index is actuator 0..15
struct ActuatorState {
  std::array<std::int32_t, kActuatorCount> position_count{};
  std::array<std::int32_t, kActuatorCount> velocity_rpm{};
  std::array<std::int16_t, kActuatorCount> current_mA{};
};

// Joint angles, velocities and estimated torques from the actuator readings
// Effort is from current_mA and the motor torque constant only
// The passive q4 of each digit follows its q3 in velocity and is NaN in effort
struct JointState {
  std::array<double, kJointCount> position_rad{};
  std::array<double, kJointCount> velocity_rad_s{};
  std::array<double, kJointCount> effort_Nm{};
};

// Raw sensor values, no unit and no normalization
// After Hand::set_tactile_bias(), the difference from the bias
struct TactileState {
  std::array<std::array<std::int32_t, kTactileTaxelsPerFinger>, kFingerCount> fingers{};
  std::array<std::int32_t, kPalmTactileCount> palm{};
};

// ------------------------------- Command echo -------------------------------

// The setpoint kind sent to each actuator, fixed values, a new kind takes the next number
enum class SetpointMode {
  None             = 0,
  ActuatorPosition = 1,
  ActuatorEffort   = 2,
};

// SetpointMode name for logs
[[nodiscard]] constexpr const char* to_string(SetpointMode mode) noexcept
{
  switch (mode) {
    case SetpointMode::None: return "None";
    case SetpointMode::ActuatorPosition: return "ActuatorPosition";
    case SetpointMode::ActuatorEffort: return "ActuatorEffort";
  }
  return "Unknown";
}

// What controlled the hand this cycle, fixed values
//   None      nothing sent, the lifecycle is Connected or Faulted
//   Command   the received command
//   Internal  the SDK itself: quick stop, homing, the hold after run(), or the idle before homing
enum class CommandSource {
  None     = 0,
  Command  = 1,
  Internal = 2,
};

// CommandSource name for logs
[[nodiscard]] constexpr const char* to_string(CommandSource source) noexcept
{
  switch (source) {
    case CommandSource::None: return "None";
    case CommandSource::Command: return "Command";
    case CommandSource::Internal: return "Internal";
  }
  return "Unknown";
}

// One array holds the 16 active joints or the 16 actuators
static_assert(kActiveJointCount == kActuatorCount);

// target is what the command asked for, NaN for Idle
// setpoint is what each actuator was sent, encoder count or 0.1% of rated current
// Both are NaN unless source is Command
struct CommandedState {
  CommandMode command_mode{CommandMode::Idle};
  std::array<double, kActuatorCount> target{};
  SetpointMode setpoint_mode{SetpointMode::None};
  std::array<double, kActuatorCount> setpoint{};
  CommandSource source{CommandSource::None};
};

// -------------------------------- Hand state --------------------------------

// timestamp is CLOCK_REALTIME ns, stamped once per cycle whether or not a frame arrived
// It stops advancing in Faulted, and 0 = unset
struct HandState {
  std::int64_t timestamp{};
  ActuatorState actuators{};
  JointState joints{};
  TactileState tactile{};
  CommandedState commanded{};
};

}  // namespace aidin_hand2
