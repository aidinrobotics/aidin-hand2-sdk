#pragma once

#include <array>
#include <type_traits>
#include <variant>

#include <aidin_hand2/types/command.hpp>
#include <aidin_hand2/types/config.hpp>
#include <aidin_hand2/types/description.hpp>

namespace aidin_hand2
{

using ControllerCommand =
    std::variant<Idle, JointPositionCommand, JointImpedanceCommand,
                 ActuatorPositionCommand, ActuatorEffortCommand>;

inline CommandMode to_command_mode(const ControllerCommand& command)
{
  return std::visit(
      [](const auto& active) -> CommandMode {
        using T = std::decay_t<decltype(active)>;
        if constexpr (std::is_same_v<T, JointPositionCommand>) return CommandMode::JointPosition;
        else if constexpr (std::is_same_v<T, JointImpedanceCommand>) return CommandMode::JointImpedance;
        else if constexpr (std::is_same_v<T, ActuatorPositionCommand>) return CommandMode::ActuatorPosition;
        else if constexpr (std::is_same_v<T, ActuatorEffortCommand>) return CommandMode::ActuatorEffort;
        else return CommandMode::Idle;
      },
      command);
}

// One RT buffer slot, so the controller command and the effort cap reach the loop together
struct HandCommand {
  ControllerCommand controller{Idle{}};
  std::array<double, kActuatorCount> max_effort_pct{};
};

// One RT buffer slot, so both controller configs reach the loop together
struct ControllerConfig {
  JointPositionConfig  joint_position{};
  JointImpedanceConfig joint_impedance{};
};

}  // namespace aidin_hand2
