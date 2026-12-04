#pragma once

#include <array>
#include <type_traits>
#include <variant>

#include <aidin_hand2/types/command.hpp>
#include <aidin_hand2/types/config.hpp>
#include <aidin_hand2/types/description.hpp>

namespace aidin_hand2
{

// The realtime path's commands, fixed-size copies of the public ones

struct JointPositionTarget {
  std::array<double, kActiveJointCount> target{};
};

struct JointImpedanceTarget {
  std::array<double, kActiveJointCount> target{};
};

struct ActuatorPositionTarget {
  std::array<double, kActuatorCount> target{};
};

struct ActuatorEffortTarget {
  std::array<double, kActuatorCount> target{};
};

using ControllerCommand =
    std::variant<Idle, JointPositionTarget, JointImpedanceTarget,
                 ActuatorPositionTarget, ActuatorEffortTarget>;

inline CommandMode to_command_mode(const ControllerCommand& command)
{
  return std::visit(
      [](const auto& active) -> CommandMode {
        using T = std::decay_t<decltype(active)>;
        if constexpr (std::is_same_v<T, JointPositionTarget>) return CommandMode::JointPosition;
        else if constexpr (std::is_same_v<T, JointImpedanceTarget>) return CommandMode::JointImpedance;
        else if constexpr (std::is_same_v<T, ActuatorPositionTarget>) return CommandMode::ActuatorPosition;
        else if constexpr (std::is_same_v<T, ActuatorEffortTarget>) return CommandMode::ActuatorEffort;
        else return CommandMode::Idle;
      },
      command);
}

// The stiffness a loop starts from before the staged config reaches it, JointImpedanceConfig(description)'s
constexpr std::array<double, kActiveJointCount> default_stiffness()
{
  std::array<double, kActiveJointCount> stiffness{};
  for (double& value : stiffness) value = 0.8;
  return stiffness;
}

// JointImpedanceConfig with a fixed-size stiffness, starting from the public defaults
struct JointImpedanceSettings {
  std::array<double, kActiveJointCount> stiffness = default_stiffness();
  bool filter_enabled = JointImpedanceConfig{}.filter_enabled;
  double cutoff_freq = JointImpedanceConfig{}.cutoff_freq;
};

// One RT buffer slot, so the controller command and the effort cap reach the loop together
struct HandCommand {
  ControllerCommand controller{Idle{}};
  std::array<double, kActuatorCount> max_effort_pct{};
};

// One RT buffer slot, so both controller configs reach the loop together
struct ControllerConfig {
  JointPositionConfig    joint_position{};
  JointImpedanceSettings joint_impedance{};
};

}  // namespace aidin_hand2
