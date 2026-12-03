// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>

#include <aidin_hand2/export.hpp>
#include <aidin_hand2/types/description.hpp>

namespace aidin_hand2
{

// ------------------------------- Command mode -------------------------------

// Fixed values, a new mode takes the next number
enum class CommandMode {
  Idle             = 0,
  JointPosition    = 1,
  JointImpedance   = 2,
  ActuatorPosition = 3,
  ActuatorEffort   = 4,
};

// CommandMode name for logs
[[nodiscard]] constexpr const char* to_string(CommandMode mode) noexcept
{
  switch (mode) {
    case CommandMode::Idle: return "Idle";
    case CommandMode::JointPosition: return "JointPosition";
    case CommandMode::JointImpedance: return "JointImpedance";
    case CommandMode::ActuatorPosition: return "ActuatorPosition";
    case CommandMode::ActuatorEffort: return "ActuatorEffort";
  }
  return "Unknown";
}

// --------------------------------- Commands ---------------------------------

struct Idle {};

// Target in rad, clamp() pulls it into the reachable workspace
struct JointPositionCommand {
  std::array<double, kActiveJointCount> target{};

  AIDIN_HAND2_EXPORT void clamp();
};

// Target in rad, clamp() pulls it into the reachable workspace
// Gains live in ControllerConfig
struct JointImpedanceCommand {
  std::array<double, kActiveJointCount> target{};

  AIDIN_HAND2_EXPORT void clamp();
};

// Target in encoder count
struct ActuatorPositionCommand {
  std::array<double, kActuatorCount> target{};
};

// Target in 0.1% of rated current, 2000 = 200%
struct ActuatorEffortCommand {
  std::array<double, kActuatorCount> target{};
};

}  // namespace aidin_hand2
