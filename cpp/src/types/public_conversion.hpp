#pragma once

#include <aidin_hand2/types/command.hpp>
#include <aidin_hand2/types/config.hpp>
#include <aidin_hand2/types/diagnostics.hpp>
#include <aidin_hand2/types/state.hpp>

#include "types/hand_command.hpp"
#include "types/hand_snapshot.hpp"

namespace aidin_hand2
{

// Between the realtime types and the public ones, used only at the public API boundary

[[nodiscard]] HandState to_public(const HandSnapshot& snapshot);
[[nodiscard]] TactileState to_public(const TactileSnapshot& snapshot);
[[nodiscard]] Diagnostics to_public(const DiagnosticsSnapshot& snapshot);
[[nodiscard]] JointImpedanceConfig to_public(const JointImpedanceSettings& settings);

[[nodiscard]] JointPositionTarget to_target(const JointPositionCommand& command);
[[nodiscard]] JointImpedanceTarget to_target(const JointImpedanceCommand& command);
[[nodiscard]] ActuatorPositionTarget to_target(const ActuatorPositionCommand& command);
[[nodiscard]] ActuatorEffortTarget to_target(const ActuatorEffortCommand& command);

[[nodiscard]] JointImpedanceSettings to_settings(const JointImpedanceConfig& config);

}  // namespace aidin_hand2
