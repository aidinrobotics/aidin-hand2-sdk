// The one place a HandModel value picks its model: each model's file holds all of it
#include "hand_core/model/model_composition.hpp"

#include <string>

#include <aidin_hand2/types/config.hpp>
#include <aidin_hand2/types/error.hpp>
#include <aidin_hand2/types/error_codes.hpp>

namespace aidin_hand2
{

// No default, so a HandModel without a composition is a -Wswitch warning here
const ModelComposition* find_composition(HandModel model) noexcept
{
  switch (model) {
    case HandModel::Gen2: return &kGen2Composition;
    case HandModel::Gen2B: return &kGen2BComposition;
  }
  return nullptr;
}

const ModelComposition& composition_of(HandModel model)
{
  const ModelComposition* composition = find_composition(model);
  return composition != nullptr ? *composition : kGen2Composition;
}

const HandDescription* find_description(HandModel model) noexcept
{
  const ModelComposition* composition = find_composition(model);
  return composition != nullptr ? &composition->description() : nullptr;
}

const HandDescription& get_description(HandModel model)
{
  if (const HandDescription* description = find_description(model)) return *description;
  throw Exception(error_code::kHandModelInvalid, std::string("cannot get description: ") + kHandModelChoices);
}

JointImpedanceConfig::JointImpedanceConfig(const HandDescription& description)
: stiffness(description.active_joint_count, composition_of(description.model).default_stiffness)
{
}

}  // namespace aidin_hand2
