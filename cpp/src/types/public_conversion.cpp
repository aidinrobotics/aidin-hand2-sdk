#include "types/public_conversion.hpp"

#include <algorithm>
#include <cstddef>

namespace aidin_hand2
{

HandState to_public(const HandSnapshot& snapshot)
{
  HandState state{};
  state.timestamp = snapshot.timestamp;
  state.actuators.position_count = snapshot.actuators.position_count;
  state.actuators.velocity_rpm = snapshot.actuators.velocity_rpm;
  state.actuators.current_mA = snapshot.actuators.current_mA;
  state.joints.position_rad = snapshot.joints.position_rad;
  state.joints.velocity_rad_s = snapshot.joints.velocity_rad_s;
  state.joints.effort_Nm = snapshot.joints.effort_Nm;
  state.tactile = to_public(snapshot.tactile);
  state.commanded.command_mode = snapshot.commanded.command_mode;
  state.commanded.target = snapshot.commanded.target;
  state.commanded.setpoint_mode = snapshot.commanded.setpoint_mode;
  state.commanded.setpoint = snapshot.commanded.setpoint;
  state.commanded.source = snapshot.commanded.source;
  return state;
}

TactileState to_public(const TactileSnapshot& snapshot)
{
  TactileState tactile{};
  auto taxel = snapshot.values.begin();
  for (auto& finger : tactile.fingers) {
    std::copy(taxel, taxel + finger.size(), finger.begin());
    taxel += static_cast<std::ptrdiff_t>(finger.size());
  }
  std::copy(taxel, taxel + tactile.palm.size(), tactile.palm.begin());
  return tactile;
}

Diagnostics to_public(const DiagnosticsSnapshot& snapshot)
{
  Diagnostics diagnostics{};
  diagnostics.alert = snapshot.alert;
  diagnostics.lifecycle = snapshot.lifecycle;
  diagnostics.homing_state = snapshot.homing_state;
  diagnostics.error_code = snapshot.error_code;
  diagnostics.actuator_health = snapshot.actuator_health;
  diagnostics.link_health = snapshot.link_health;
  diagnostics.loop_health = snapshot.loop_health;
  diagnostics.rejected_command_count = snapshot.rejected_command_count;
  return diagnostics;
}

JointImpedanceConfig to_public(const JointImpedanceSettings& settings)
{
  JointImpedanceConfig config{};
  config.stiffness = settings.stiffness;
  config.filter_enabled = settings.filter_enabled;
  config.cutoff_freq = settings.cutoff_freq;
  return config;
}

JointPositionTarget to_target(const JointPositionCommand& command)
{
  return JointPositionTarget{command.target};
}

JointImpedanceTarget to_target(const JointImpedanceCommand& command)
{
  return JointImpedanceTarget{command.target};
}

ActuatorPositionTarget to_target(const ActuatorPositionCommand& command)
{
  return ActuatorPositionTarget{command.target};
}

ActuatorEffortTarget to_target(const ActuatorEffortCommand& command)
{
  return ActuatorEffortTarget{command.target};
}

JointImpedanceSettings to_settings(const JointImpedanceConfig& config)
{
  JointImpedanceSettings settings{};
  settings.stiffness = config.stiffness;
  settings.filter_enabled = config.filter_enabled;
  settings.cutoff_freq = config.cutoff_freq;
  return settings;
}

}  // namespace aidin_hand2
