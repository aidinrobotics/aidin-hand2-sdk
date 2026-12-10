#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <type_traits>
#include <variant>
#include <vector>

#include <aidin_hand2/types/command.hpp>
#include <aidin_hand2/types/config.hpp>
#include <aidin_hand2/types/description.hpp>

#include "types/capacity.hpp"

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

// JointImpedanceConfig(description)'s stiffness, held until the staged config arrives
constexpr std::array<double, kActiveJointCount> default_stiffness()
{
  std::array<double, kActiveJointCount> stiffness{};
  for (double& value : stiffness) value = 0.8;
  return stiffness;
}

// JointImpedanceConfig with a fixed-size stiffness
// The defaults equal JointImpedanceConfig(description)
struct JointImpedanceSettings {
  std::array<double, kActiveJointCount> stiffness = default_stiffness();
  bool filter_enabled = true;
  double cutoff_freq = 10.0;
};

// The controller command and the effort cap reach the loop together, in one RT buffer slot
struct HandCommand {
  ControllerCommand controller{Idle{}};
  std::array<double, kActuatorCount> max_effort_pct{};
};

// Both controller configs reach the loop together, in one RT buffer slot
struct ControllerConfig {
  JointPositionConfig    joint_position{};
  JointImpedanceSettings joint_impedance{};
};

// Between these and the public types, used only at the public API boundary

// A public vector into a fixed-size array, the slots past its length left at 0
template <std::size_t N>
std::array<double, N> fixed(const std::vector<double>& values)
{
  std::array<double, N> out{};
  std::copy(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(std::min(values.size(), N)), out.begin());
  return out;
}

// The stiffness cut to the description's active joint count
[[nodiscard]] inline JointImpedanceConfig to_public(const JointImpedanceSettings& settings,
                                                   const HandDescription& description)
{
  JointImpedanceConfig config(description);
  const std::size_t count = std::min(description.active_joint_count, settings.stiffness.size());
  config.stiffness.assign(settings.stiffness.begin(), settings.stiffness.begin() + static_cast<std::ptrdiff_t>(count));
  config.filter_enabled = settings.filter_enabled;
  config.cutoff_freq = settings.cutoff_freq;
  return config;
}

// After the caller has checked the length, which these do not
[[nodiscard]] inline JointPositionTarget to_target(const JointPositionCommand& command)
{
  return JointPositionTarget{fixed<kActiveJointCount>(command.target)};
}

[[nodiscard]] inline JointImpedanceTarget to_target(const JointImpedanceCommand& command)
{
  return JointImpedanceTarget{fixed<kActiveJointCount>(command.target)};
}

[[nodiscard]] inline ActuatorPositionTarget to_target(const ActuatorPositionCommand& command)
{
  return ActuatorPositionTarget{fixed<kActuatorCount>(command.target)};
}

[[nodiscard]] inline ActuatorEffortTarget to_target(const ActuatorEffortCommand& command)
{
  return ActuatorEffortTarget{fixed<kActuatorCount>(command.target)};
}

[[nodiscard]] inline JointImpedanceSettings to_settings(const JointImpedanceConfig& config)
{
  JointImpedanceSettings settings{};
  settings.stiffness = fixed<kActiveJointCount>(config.stiffness);
  settings.filter_enabled = config.filter_enabled;
  settings.cutoff_freq = config.cutoff_freq;
  return settings;
}

}  // namespace aidin_hand2
