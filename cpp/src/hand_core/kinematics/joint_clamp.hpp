#pragma once

#include <array>

#include <aidin_hand2/types/description.hpp>

namespace aidin_hand2
{

// Pulls each active joint target into its finger's reachable workspace, in place
void clamp_active_joint_targets(std::array<double, kActiveJointCount>& target);

}  // namespace aidin_hand2
