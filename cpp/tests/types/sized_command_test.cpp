// Commands, impedance config and kinematics are sized by a HandDescription
// Any other length is refused with E109

#include <cmath>
#include <cstdio>
#include <string>
#include <type_traits>
#include <vector>

#include <aidin_hand2/aidin_hand2.hpp>

#include "types/hand_command.hpp"

namespace
{

using namespace aidin_hand2;

// No command or impedance config is made without a HandDescription
static_assert(!std::is_default_constructible_v<JointPositionCommand>);
static_assert(!std::is_default_constructible_v<JointImpedanceCommand>);
static_assert(!std::is_default_constructible_v<ActuatorPositionCommand>);
static_assert(!std::is_default_constructible_v<ActuatorEffortCommand>);
static_assert(!std::is_default_constructible_v<JointImpedanceConfig>);

int g_failures = 0;

void check(bool ok, const std::string& what)
{
  if (!ok) {
    std::printf("FAIL: %s\n", what.c_str());
    ++g_failures;
  }
}

bool ends_with(const std::string& text, const std::string& tail)
{
  return text.size() >= tail.size() && text.compare(text.size() - tail.size(), tail.size(), tail) == 0;
}

// call must throw E109 with a message ending in tail
template <class Call>
void expect_length_error(Call&& call, const std::string& tail)
{
  try {
    call();
    check(false, "throws: " + tail);
  } catch (const Exception& error) {
    check(error.code() == 109, "E109: " + tail);
    check(ends_with(error.what(), tail), "message: " + tail + " (got " + error.what() + ")");
  }
}

const HandDescription& gen2() { return get_description(HandModel::Gen2); }

void test_command_sizes()
{
  const JointPositionCommand joint_position(gen2());
  const JointImpedanceCommand joint_impedance(gen2());
  const ActuatorPositionCommand actuator_position(gen2());
  const ActuatorEffortCommand actuator_effort(gen2());
  check(joint_position.target == std::vector<double>(16, 0.0), "joint position target is 16 zeros");
  check(joint_impedance.target.size() == 16, "joint impedance target is 16");
  check(actuator_position.target.size() == 16, "actuator position target is 16");
  check(actuator_effort.target == std::vector<double>(16, 0.0), "actuator effort target is 16 zeros");
}

void test_clamp()
{
  JointPositionCommand command(gen2());
  command.target.assign(21, 0.0);
  expect_length_error([&] { command.clamp(gen2()); }, "cannot clamp command: target has 21 values, expected 16");
  check(command.target.size() == 21, "a refused clamp leaves the target as it was");

  JointImpedanceCommand far(gen2());
  far.target.assign(16, 3.0);
  far.clamp(gen2());
  bool pulled_in = true;
  for (double value : far.target) pulled_in = pulled_in && std::isfinite(value) && value < 3.0;
  check(pulled_in, "clamp pulls a far target into the workspace");
}

void test_impedance_defaults()
{
  check(JointImpedanceConfig(gen2()).stiffness == std::vector<double>(16, 0.8), "the model default stiffness is 0.8");

  // The loop starts from the internal settings until the staged config reaches it
  const JointImpedanceSettings start{};
  const JointImpedanceSettings model = to_settings(JointImpedanceConfig(gen2()));
  check(start.stiffness == model.stiffness && start.filter_enabled == model.filter_enabled &&
            start.cutoff_freq == model.cutoff_freq,
        "the loop starts from the model's impedance defaults");
}

void test_kinematics()
{
  std::vector<int> encoder;
  ik_joint_to_actuator(HandModel::Gen2, std::vector<double>(16, 0.2), encoder);
  check(encoder.size() == 16, "ik_joint_to_actuator gives 16");

  std::vector<double> joint;
  fk_actuator_to_joint(HandModel::Gen2, encoder, joint);
  check(joint.size() == 21, "fk_actuator_to_joint gives 21");

  std::vector<double> task;
  fk_actuator_to_task(HandModel::Gen2, encoder, task);
  check(task.size() == 15, "fk_actuator_to_task gives 15");
  std::vector<double> active_out;
  ik_task_to_joint(HandModel::Gen2, task, active_out);
  check(active_out.size() == 16, "ik_task_to_joint gives 16");
  ik_oriented_task_to_joint(HandModel::Gen2, std::vector<double>(18, 0.0), active_out);
  check(active_out.size() == 16, "ik_oriented_task_to_joint gives 16");

  std::vector<int> encoder_out;
  expect_length_error([&] { fk_actuator_to_joint(HandModel::Gen2, std::vector<int>(15, 0), joint); },
                      "cannot compute kinematics: encoder has 15 values, expected 16");
  expect_length_error([&] { ik_joint_to_actuator(HandModel::Gen2, std::vector<double>(21, 0.0), encoder_out); },
                      "cannot compute kinematics: active_joint has 21 values, expected 16");
  expect_length_error([&] { ik_task_to_joint(HandModel::Gen2, std::vector<double>(18, 0.0), active_out); },
                      "cannot compute kinematics: task has 18 values, expected 15");
  expect_length_error([&] { ik_oriented_task_to_joint(HandModel::Gen2, std::vector<double>(15, 0.0), active_out); },
                      "cannot compute kinematics: oriented_task has 15 values, expected 18");

  std::vector<double> kept(3, 7.0);
  expect_length_error([&] { fk_actuator_to_joint(HandModel::Gen2, std::vector<int>(15, 0), kept); },
                      "cannot compute kinematics: encoder has 15 values, expected 16");
  check(kept == std::vector<double>(3, 7.0), "a refused call leaves the output unchanged");

  try {
    fk_actuator_to_joint(static_cast<HandModel>(7), encoder, joint);
    check(false, "an invalid model throws");
  } catch (const Exception& error) {
    check(error.code() == 103 &&
              std::string(error.what()) ==
                  "[E103] cannot compute kinematics: hand_model must be HandModel::Gen2 or HandModel::Gen2B",
          std::string("an invalid model names the kinematics call, got ") + error.what());
  }
}

// Hand refuses a wrong length before it checks the lifecycle, answering false and logging E109
void test_length_through_hand()
{
  std::vector<std::string> messages;
  set_log_to_console(false);
  set_log_callback([&](const LogRecord& record) {
    if (record.code == 109) messages.push_back(record.message);
  });

  HandManager manager;
  Hand hand = manager.create(HandConfig{"ah2_no_such_iface", HandSide::Left, HandModel::Gen2});
  JointPositionCommand command(hand.get_description());
  command.target.assign(21, 0.0);
  check(!hand.set_command(command), "a 21 value command answers false");
  check(!hand.set_max_effort(std::vector<double>(15, 500.0)), "15 max effort values answer false");
  manager.destroy(hand);
  set_log_callback(nullptr);

  check(messages == std::vector<std::string>{"cannot set command: target has 21 values, expected 16",
                                             "cannot set max effort: limit has 15 values, expected 16"},
        "each refusal logs its E109 line");
}

}  // namespace

int main()
{
  test_command_sizes();
  test_clamp();
  test_impedance_defaults();
  test_kinematics();
  test_length_through_hand();
  if (g_failures == 0) {
    std::printf("sized_command_test: PASS\n");
  }
  return g_failures;
}
