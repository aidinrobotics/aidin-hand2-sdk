#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include <aidin_hand2/types/description.hpp>
#include <aidin_hand2/types/diagnostics.hpp>
#include <aidin_hand2/types/state.hpp>

#include "types/capacity.hpp"

namespace aidin_hand2
{

// The realtime path's state, fixed-size so that RealtimeBuffer can hold it
// The public readers copy it out at the hand model's sizes

// Thumb, index, middle, ring and baby of 17 taxels each, then the palm
inline constexpr std::size_t kTaxelCapacity = kFingerCount * kTactileTaxelsPerFinger + kPalmTactileCount;

// The CAN frames the hand sends, in canfd::StateFrame order
inline constexpr std::size_t kFrameCapacity = 12;

struct ActuatorSnapshot {
  std::array<std::int32_t, kActuatorCount> position_count{};
  std::array<std::int32_t, kActuatorCount> velocity_rpm{};
  std::array<std::int16_t, kActuatorCount> current_mA{};
};

struct JointSnapshot {
  std::array<double, kJointCount> position_rad{};
  std::array<double, kJointCount> velocity_rad_s{};
  std::array<double, kJointCount> effort_Nm{};
};

struct TactileSnapshot {
  std::array<std::int32_t, kTaxelCapacity> values{};
};

// One array holds the active joints or the actuators
static_assert(kActiveJointCount == kActuatorCount);

struct CommandedSnapshot {
  CommandMode command_mode{CommandMode::Idle};
  std::array<double, kActuatorCount> target{};
  SetpointMode setpoint_mode{SetpointMode::None};
  std::array<double, kActuatorCount> setpoint{};
  CommandSource source{CommandSource::None};
};

struct HandSnapshot {
  std::int64_t timestamp{};
  ActuatorSnapshot actuators{};
  JointSnapshot joints{};
  TactileSnapshot tactile{};
  CommandedSnapshot commanded{};
};

struct DiagnosticsSnapshot {
  Alert alert{};
  HandLifecycle lifecycle{HandLifecycle::Disconnected};
  HomingState homing_state{HomingState::NotRun};
  std::uint16_t error_code{};
  std::array<ActuatorHealth, kActuatorCount> actuator_health{};
  std::array<float, kFrameCapacity> link_health{};
  LoopHealth loop_health{};
  std::uint64_t rejected_command_count{};
};

}  // namespace aidin_hand2
