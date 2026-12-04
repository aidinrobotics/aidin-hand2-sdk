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

// The first count values of each snapshot array into out, at the description's sizes
// out keeps its storage when it already has them, and is resized when it does not
void to_public(const HandSnapshot& snapshot, const HandDescription& description, HandState& out);
void to_public(const TactileSnapshot& snapshot, const HandDescription& description, TactileState& out);
void to_public(const DiagnosticsSnapshot& snapshot, const HandDescription& description, Diagnostics& out);

[[nodiscard]] JointImpedanceConfig to_public(const JointImpedanceSettings& settings, const HandDescription& description);

// After the caller has checked the length, which these do not
[[nodiscard]] JointPositionTarget to_target(const JointPositionCommand& command);
[[nodiscard]] JointImpedanceTarget to_target(const JointImpedanceCommand& command);
[[nodiscard]] ActuatorPositionTarget to_target(const ActuatorPositionCommand& command);
[[nodiscard]] ActuatorEffortTarget to_target(const ActuatorEffortCommand& command);

[[nodiscard]] JointImpedanceSettings to_settings(const JointImpedanceConfig& config);

}  // namespace aidin_hand2
