#pragma once

#include <aidin_hand2/types/description.hpp>

namespace aidin_hand2
{

// The description of model, nullptr for a value outside HandModel
[[nodiscard]] const HandDescription* find_description(HandModel model) noexcept;

// What a message refusing a value outside HandModel ends with, after "cannot <action>: "
inline constexpr const char* kHandModelChoices = "hand_model must be HandModel::Gen2 or HandModel::Gen2B";

}  // namespace aidin_hand2
