#include "types/public_conversion.hpp"

#include <algorithm>
#include <cstddef>

namespace aidin_hand2
{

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

namespace
{

// The first count values of in, which holds at least that many
template <class T, std::size_t N>
void copy_first(const std::array<T, N>& in, std::size_t count, std::vector<T>& out)
{
  out.assign(in.begin(), in.begin() + static_cast<std::ptrdiff_t>(std::min(count, N)));
}

// A joint command's target is per active joint, an actuator command's per actuator, Idle has none
std::size_t target_count(CommandMode mode, const HandDescription& description)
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

}  // namespace

void to_public(const HandSnapshot& snapshot, const HandDescription& description, HandState& out)
{
  out.timestamp = snapshot.timestamp;
  copy_first(snapshot.actuators.position_count, description.actuator_count, out.actuators.position_count);
  copy_first(snapshot.actuators.velocity_rpm, description.actuator_count, out.actuators.velocity_rpm);
  copy_first(snapshot.actuators.current_mA, description.actuator_count, out.actuators.current_mA);
  copy_first(snapshot.joints.position_rad, description.joint_count, out.joints.position_rad);
  copy_first(snapshot.joints.velocity_rad_s, description.joint_count, out.joints.velocity_rad_s);
  copy_first(snapshot.joints.effort_Nm, description.joint_count, out.joints.effort_Nm);
  to_public(snapshot.tactile, description, out.tactile);

  // Room for the longest target once, so that a change of command never reallocates
  const std::size_t longest = std::max(description.active_joint_count, description.actuator_count);
  if (out.commanded.target.capacity() < longest) out.commanded.target.reserve(longest);
  out.commanded.command_mode = snapshot.commanded.command_mode;
  copy_first(snapshot.commanded.target, target_count(snapshot.commanded.command_mode, description),
             out.commanded.target);
  out.commanded.setpoint_mode = snapshot.commanded.setpoint_mode;
  copy_first(snapshot.commanded.setpoint, description.actuator_count, out.commanded.setpoint);
  out.commanded.source = snapshot.commanded.source;
}

void to_public(const TactileSnapshot& snapshot, const HandDescription& description, TactileState& out)
{
  if (!detail::TactileStateAccess::same_layout(out, description)) out = TactileState(description);
  const std::size_t count = std::min(description.taxel_count, snapshot.values.size());
  std::copy(snapshot.values.begin(), snapshot.values.begin() + static_cast<std::ptrdiff_t>(count),
            detail::TactileStateAccess::values(out));
}

void to_public(const DiagnosticsSnapshot& snapshot, const HandDescription& description, Diagnostics& out)
{
  out.alert = snapshot.alert;
  out.lifecycle = snapshot.lifecycle;
  out.homing_state = snapshot.homing_state;
  out.error_code = snapshot.error_code;
  copy_first(snapshot.actuator_health, description.actuator_count, out.actuator_health);
  copy_first(snapshot.link_health, description.frame_names.size(), out.link_health);
  out.loop_health = snapshot.loop_health;
  out.rejected_command_count = snapshot.rejected_command_count;
}

JointImpedanceConfig to_public(const JointImpedanceSettings& settings, const HandDescription& description)
{
  JointImpedanceConfig config(description);
  copy_first(settings.stiffness, description.active_joint_count, config.stiffness);
  config.filter_enabled = settings.filter_enabled;
  config.cutoff_freq = settings.cutoff_freq;
  return config;
}

namespace
{

// A public vector into a fixed-size array, the slots past its length left at 0
template <std::size_t N>
std::array<double, N> fixed(const std::vector<double>& values)
{
  std::array<double, N> out{};
  std::copy(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(std::min(values.size(), N)), out.begin());
  return out;
}

}  // namespace

JointPositionTarget to_target(const JointPositionCommand& command)
{
  return JointPositionTarget{fixed<kActiveJointCount>(command.target)};
}

JointImpedanceTarget to_target(const JointImpedanceCommand& command)
{
  return JointImpedanceTarget{fixed<kActiveJointCount>(command.target)};
}

ActuatorPositionTarget to_target(const ActuatorPositionCommand& command)
{
  return ActuatorPositionTarget{fixed<kActuatorCount>(command.target)};
}

ActuatorEffortTarget to_target(const ActuatorEffortCommand& command)
{
  return ActuatorEffortTarget{fixed<kActuatorCount>(command.target)};
}

JointImpedanceSettings to_settings(const JointImpedanceConfig& config)
{
  JointImpedanceSettings settings{};
  settings.stiffness = fixed<kActiveJointCount>(config.stiffness);
  settings.filter_enabled = config.filter_enabled;
  settings.cutoff_freq = config.cutoff_freq;
  return settings;
}

}  // namespace aidin_hand2
