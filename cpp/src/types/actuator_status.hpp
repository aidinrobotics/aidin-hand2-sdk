#pragma once

#include <array>

#include <aidin_hand2/types/description.hpp>
#include <aidin_hand2/types/diagnostics.hpp>

namespace aidin_hand2
{

// Each actuator's enable and error code as the frames carry them, what the loop decides on
struct ActuatorStatus {
  std::array<bool, kActuatorCount> enabled{};
  std::array<ActuatorErrorCode, kActuatorCount> error_code{};
};

}  // namespace aidin_hand2
