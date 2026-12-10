#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include <aidin_hand2/types/description.hpp>
#include <aidin_hand2/types/diagnostics.hpp>
#include <aidin_hand2/types/state.hpp>

#include "types/capacity.hpp"

namespace aidin_hand2
{

// The realtime path's state, fixed-size and trivially copyable
// The public readers copy it out at the hand model's sizes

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

// Every interval NaN, as CommsHealth shows a link that is not Ok
template <std::size_t N>
constexpr std::array<float, N> nan_intervals()
{
  std::array<float, N> intervals{};
  for (std::size_t i = 0; i < N; ++i) intervals[i] = std::numeric_limits<float>::quiet_NaN();
  return intervals;
}

struct CommsHealthSnapshot {
  std::array<CommsStatus, kFrameCapacity> receive_status{};
  std::array<float, kFrameCapacity> receive_interval_ms = nan_intervals<kFrameCapacity>();
  std::array<CommsStatus, kTransmitCapacity> transmit_status{};
  std::array<float, kTransmitCapacity> transmit_interval_ms = nan_intervals<kTransmitCapacity>();
};

struct DiagnosticsSnapshot {
  Alert alert{};
  HandLifecycle lifecycle{HandLifecycle::Disconnected};
  HomingState homing_state{HomingState::NotRun};
  std::uint16_t error_code{};
  std::array<ActuatorHealth, kActuatorCount> actuator_health{};
  CommsHealthSnapshot comms_health{};
  LoopHealth loop_health{};
  std::uint64_t rejected_command_count{};
};

// The SDK fills TactileState's buffer, which the public API only reads
struct detail::TactileStateAccess {
  // Whether state already has description's taxel count and area positions
  static bool same_layout(const TactileState& state, const HandDescription& description)
  {
    if (state.values_.size() != description.taxel_count) return false;
    const TactileState::Areas expected = TactileState::areas_of(description);
    for (std::size_t i = 0; i < expected.size(); ++i) {
      if (state.areas_[i].start != expected[i].start || state.areas_[i].count != expected[i].count) return false;
    }
    return true;
  }

  static std::int32_t* values(TactileState& state) { return state.values_.data(); }
};

// The first count values of in, at most N
template <class T, std::size_t N>
void copy_first(const std::array<T, N>& in, std::size_t count, std::vector<T>& out)
{
  out.assign(in.begin(), in.begin() + static_cast<std::ptrdiff_t>(std::min(count, N)));
}

// Per active joint for a joint command, per actuator for an actuator command, 0 for Idle
inline std::size_t target_count(CommandMode mode, const HandDescription& description)
{
  switch (mode) {
    case CommandMode::JointPosition:
    case CommandMode::JointImpedance: return description.active_joint_count;
    case CommandMode::ActuatorPosition:
    case CommandMode::ActuatorEffort: return description.actuator_count;
    case CommandMode::Idle: return 0;
  }
  return 0;
}

// Each snapshot array into out, cut to the description's sizes
// out keeps its storage when already at those sizes and is resized otherwise
inline void to_public(const TactileSnapshot& snapshot, const HandDescription& description, TactileState& out)
{
  if (!detail::TactileStateAccess::same_layout(out, description)) out = TactileState(description);
  const std::size_t count = std::min(description.taxel_count, snapshot.values.size());
  std::copy(snapshot.values.begin(), snapshot.values.begin() + static_cast<std::ptrdiff_t>(count),
            detail::TactileStateAccess::values(out));
}

inline void to_public(const HandSnapshot& snapshot, const HandDescription& description, HandState& out)
{
  out.timestamp = snapshot.timestamp;
  copy_first(snapshot.actuators.position_count, description.actuator_count, out.actuators.position_count);
  copy_first(snapshot.actuators.velocity_rpm, description.actuator_count, out.actuators.velocity_rpm);
  copy_first(snapshot.actuators.current_mA, description.actuator_count, out.actuators.current_mA);
  copy_first(snapshot.joints.position_rad, description.joint_count, out.joints.position_rad);
  copy_first(snapshot.joints.velocity_rad_s, description.joint_count, out.joints.velocity_rad_s);
  copy_first(snapshot.joints.effort_Nm, description.joint_count, out.joints.effort_Nm);
  to_public(snapshot.tactile, description, out.tactile);

  // A change of command does not reallocate the target
  const std::size_t longest = std::max(description.active_joint_count, description.actuator_count);
  if (out.commanded.target.capacity() < longest) out.commanded.target.reserve(longest);
  out.commanded.command_mode = snapshot.commanded.command_mode;
  copy_first(snapshot.commanded.target, target_count(snapshot.commanded.command_mode, description),
             out.commanded.target);
  out.commanded.setpoint_mode = snapshot.commanded.setpoint_mode;
  copy_first(snapshot.commanded.setpoint, description.actuator_count, out.commanded.setpoint);
  out.commanded.source = snapshot.commanded.source;
}

inline void to_public(const DiagnosticsSnapshot& snapshot, const HandDescription& description, Diagnostics& out)
{
  out.alert = snapshot.alert;
  out.lifecycle = snapshot.lifecycle;
  out.homing_state = snapshot.homing_state;
  out.error_code = snapshot.error_code;
  copy_first(snapshot.actuator_health, description.actuator_count, out.actuator_health);
  copy_first(snapshot.comms_health.receive_status, description.receive_names.size(),
             out.comms_health.receive_status);
  copy_first(snapshot.comms_health.receive_interval_ms, description.receive_names.size(),
             out.comms_health.receive_interval_ms);
  copy_first(snapshot.comms_health.transmit_status, description.transmit_names.size(),
             out.comms_health.transmit_status);
  copy_first(snapshot.comms_health.transmit_interval_ms, description.transmit_names.size(),
             out.comms_health.transmit_interval_ms);
  out.loop_health = snapshot.loop_health;
  out.rejected_command_count = snapshot.rejected_command_count;
}

}  // namespace aidin_hand2
