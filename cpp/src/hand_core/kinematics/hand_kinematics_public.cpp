#include <aidin_hand2/hand/hand_kinematics.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <string>

#include <aidin_hand2/types/error.hpp>
#include <aidin_hand2/types/error_codes.hpp>

#include "hand_core/kinematics/kinematics.hpp"
#include "hand_core/model/description_table.hpp"
#include "hand_core/model/model_composition.hpp"

// Each call takes the hand model, checks the input length against its description and runs its
// solver on fixed-size copies

namespace aidin_hand2
{

namespace
{

// The description of hand_model, throws E103 for a value outside HandModel
const HandDescription& description_of(HandModel hand_model)
{
  if (const HandDescription* description = find_description(hand_model)) return *description;
  throw Exception(error_code::kHandModelInvalid, std::string("cannot compute kinematics: ") + kHandModelChoices);
}

// input as a fixed-size array, after checking it holds expected values
template <class T, std::size_t N>
std::array<T, N> fixed_input(const std::vector<T>& input, std::size_t expected, const char* name)
{
  if (input.size() != expected) {
    throw Exception(error_code::kArrayLengthInvalid, std::string("cannot compute kinematics: ") + name + " has " +
                                                         std::to_string(input.size()) + " values, expected " +
                                                         std::to_string(expected));
  }
  std::array<T, N> fixed{};
  std::copy(input.begin(), input.begin() + static_cast<std::ptrdiff_t>(std::min(expected, N)), fixed.begin());
  return fixed;
}

// The first count values of fixed into out
template <class T, std::size_t N>
void output(const std::array<T, N>& fixed, std::size_t count, std::vector<T>& out)
{
  out.assign(fixed.begin(), fixed.begin() + static_cast<std::ptrdiff_t>(std::min(count, N)));
}

}  // namespace

// ---------------------------- Forward kinematics ----------------------------

void fk_actuator_to_joint(HandModel hand_model, const std::vector<int>& encoder, std::vector<double>& joint)
{
  const HandDescription& description = description_of(hand_model);
  const auto input = fixed_input<int, kinematics::ACTUATOR_NUM>(encoder, description.actuator_count, "encoder");
  std::array<double, kinematics::JOINT_NUM> joint_fixed{};
  std::array<double, kinematics::TASK_NUM> task_fixed{};
  composition_of(hand_model).solver.fk_actuator_to_joint(input, joint_fixed, task_fixed);
  output(joint_fixed, description.joint_count, joint);
}

std::vector<double> fk_actuator_to_joint(HandModel hand_model, const std::vector<int>& encoder)
{
  std::vector<double> joint;
  fk_actuator_to_joint(hand_model, encoder, joint);
  return joint;
}

void fk_actuator_to_task(HandModel hand_model, const std::vector<int>& encoder, std::vector<double>& task)
{
  const HandDescription& description = description_of(hand_model);
  const auto input = fixed_input<int, kinematics::ACTUATOR_NUM>(encoder, description.actuator_count, "encoder");
  std::array<double, kinematics::JOINT_NUM> joint_fixed{};
  std::array<double, kinematics::TASK_NUM> task_fixed{};
  composition_of(hand_model).solver.fk_actuator_to_joint(input, joint_fixed, task_fixed);
  output(task_fixed, description.task_count, task);
}

std::vector<double> fk_actuator_to_task(HandModel hand_model, const std::vector<int>& encoder)
{
  std::vector<double> task;
  fk_actuator_to_task(hand_model, encoder, task);
  return task;
}

// ---------------------------- Inverse kinematics ----------------------------

void ik_joint_to_actuator(HandModel hand_model, const std::vector<double>& active_joint, std::vector<int>& encoder)
{
  const HandDescription& description = description_of(hand_model);
  const auto input = fixed_input<double, kinematics::ACTIVE_JOINT_NUM>(active_joint, description.active_joint_count,
                                                                       "active_joint");
  std::array<int, kinematics::ACTUATOR_NUM> encoder_fixed{};
  composition_of(hand_model).solver.ik_joint_to_actuator(input, encoder_fixed);
  output(encoder_fixed, description.actuator_count, encoder);
}

std::vector<int> ik_joint_to_actuator(HandModel hand_model, const std::vector<double>& active_joint)
{
  std::vector<int> encoder;
  ik_joint_to_actuator(hand_model, active_joint, encoder);
  return encoder;
}

void ik_task_to_joint(HandModel hand_model, const std::vector<double>& task, std::vector<double>& active_joint)
{
  const HandDescription& description = description_of(hand_model);
  const auto input = fixed_input<double, kinematics::TASK_NUM>(task, description.task_count, "task");
  std::array<double, kinematics::ACTIVE_JOINT_NUM> active_fixed{};
  composition_of(hand_model).solver.ik_task_to_joint(input, active_fixed);
  output(active_fixed, description.active_joint_count, active_joint);
}

std::vector<double> ik_task_to_joint(HandModel hand_model, const std::vector<double>& task)
{
  std::vector<double> active_joint;
  ik_task_to_joint(hand_model, task, active_joint);
  return active_joint;
}

void ik_oriented_task_to_joint(HandModel hand_model, const std::vector<double>& oriented_task,
                               std::vector<double>& active_joint)
{
  const HandDescription& description = description_of(hand_model);
  const auto input = fixed_input<double, kinematics::ORIENTED_TASK_NUM>(oriented_task,
                                                                        description.oriented_task_count,
                                                                        "oriented_task");
  std::array<double, kinematics::ACTIVE_JOINT_NUM> active_fixed{};
  composition_of(hand_model).solver.ik_oriented_task_to_joint(input, active_fixed);
  output(active_fixed, description.active_joint_count, active_joint);
}

std::vector<double> ik_oriented_task_to_joint(HandModel hand_model, const std::vector<double>& oriented_task)
{
  std::vector<double> active_joint;
  ik_oriented_task_to_joint(hand_model, oriented_task, active_joint);
  return active_joint;
}

}  // namespace aidin_hand2
