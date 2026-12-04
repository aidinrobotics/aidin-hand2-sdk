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

  // Nm/rad per active joint at stiffness 1; the long finger j3 follows the pose instead
  std::array<double, kActiveJointCount> hard_stiffness;

  ActuatorConstants actuator;

  // The stiffness JointImpedanceConfig(description) puts on every active joint, 0..1 of hard_stiffness
  double default_stiffness;

  // The public layout, a function so that a composition is a compile-time constant
  const HandDescription& (*description)();
};

// The composition of model, nullptr for a value outside HandModel
[[nodiscard]] const ModelComposition* find_composition(HandModel model) noexcept;

// The composition of a hand model, Gen2's for a value outside HandModel
const ModelComposition& composition_of(HandModel model);

// The description of model, nullptr for a value outside HandModel
[[nodiscard]] const HandDescription* find_description(HandModel model) noexcept;

// What a message refusing a value outside HandModel ends with, after "cannot <action>: "
inline constexpr const char* kHandModelChoices = "hand_model must be HandModel::Gen2 or HandModel::Gen2B";

// In model/gen2/gen2.cpp and model/gen2b/gen2b.cpp
extern const ModelComposition kGen2Composition;
extern const ModelComposition kGen2BComposition;

}  // namespace aidin_hand2
