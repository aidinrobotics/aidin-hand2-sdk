#pragma once

#include <array>

#include <aidin_hand2/types/description.hpp>

#include "hand_core/kinematics/kinematics.hpp"
#include "types/actuator_constants.hpp"
#include "types/capacity.hpp"

namespace aidin_hand2
{

// What a hand model is composed of, everything of one model in its own file
struct ModelComposition {
  const kinematics::Solver& solver;

  // Nm/rad per active joint at stiffness 1, the long finger j3 computed from the pose
  std::array<double, kActiveJointCount> hard_stiffness;

  ActuatorConstants actuator;

  // The stiffness JointImpedanceConfig(description) gives every active joint, 0..1
  double default_stiffness;

  // Lengths of the task and oriented task vectors of the kinematics
  std::size_t task_length;
  std::size_t oriented_task_length;

  // Per joint
  std::array<double, kJointCount> joint_lower_deg;
  std::array<double, kJointCount> joint_upper_deg;

  double control_period_ms;

  // The public layout, built on the first call
  const HandDescription& (*description)();
};

// nullptr for a value outside HandModel
[[nodiscard]] const ModelComposition* find_composition(HandModel model) noexcept;

// Gen2's for a value outside HandModel
const ModelComposition& composition_of(HandModel model);

// nullptr for a value outside HandModel
[[nodiscard]] const HandDescription* find_description(HandModel model) noexcept;

// What a message refusing a value outside HandModel ends with, after "cannot <action>: "
inline constexpr const char* kHandModelChoices = "hand_model must be HandModel::Gen2 or HandModel::Gen2B";

// In model/gen2/gen2.cpp and model/gen2b/gen2b.cpp
extern const ModelComposition kGen2Composition;
extern const ModelComposition kGen2BComposition;

}  // namespace aidin_hand2
