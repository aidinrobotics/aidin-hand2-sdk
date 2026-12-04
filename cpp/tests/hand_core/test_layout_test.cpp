// The public boundary follows the description, not the Gen2 sizes
// Gen2 and Gen2B share every count, so a 16 left at the boundary passes every other test. This one
// builds a HandCore from a layout with other counts (actuator 15, joint 18, active joint 14, four
// fingers, taxel 100) and reads every public array through it, without connecting

#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include <aidin_hand2/aidin_hand2.hpp>

#include "hand_core/hand_core.hpp"
#include "hand_core/model/model_composition.hpp"

namespace aidin_hand2::test
{
struct HandCoreTestPeer {
  static std::unique_ptr<HandCore> make(const HandConfig& config, const ModelComposition& composition)
  {
    return std::unique_ptr<HandCore>(new HandCore(config, composition));
  }
};
}  // namespace aidin_hand2::test

namespace
{

using namespace aidin_hand2;
using test::HandCoreTestPeer;

int g_failures = 0;

void check(bool ok, const std::string& what)
{
  if (!ok) {
    std::printf("FAIL: %s\n", what.c_str());
    ++g_failures;
  }
}

// Four fingers, no baby, every count different from Gen2
const HandDescription& test_layout()
{
  static const HandDescription description = [] {
    HandDescription out = get_description(HandModel::Gen2);
    out.actuator_count      = 15;
    out.joint_count         = 18;
    out.active_joint_count  = 14;
    out.finger_count        = 4;
    out.taxel_count         = 100;
    out.fingers = {Finger::Thumb, Finger::Index, Finger::Middle, Finger::Ring};
    out.actuator_names.resize(15);
    out.actuator_finger.assign(4, Finger::Thumb);
    out.actuator_finger.insert(out.actuator_finger.end(), 4, Finger::Index);
    out.actuator_finger.insert(out.actuator_finger.end(), 4, Finger::Middle);
    out.actuator_finger.insert(out.actuator_finger.end(), 3, Finger::Ring);
    out.joint_names.resize(18);
    out.joint_finger.assign(5, Finger::Thumb);
    out.joint_finger.insert(out.joint_finger.end(), 5, Finger::Index);
    out.joint_finger.insert(out.joint_finger.end(), 4, Finger::Middle);
    out.joint_finger.insert(out.joint_finger.end(), 4, Finger::Ring);
    out.active_joints  = {0, 1, 2, 3, 5, 6, 7, 8, 10, 11, 12, 14, 15, 16};
    out.passive_joints = {4, 9, 13, 17};
    out.joint_lower_rad.resize(18);
    out.joint_upper_rad.resize(18);
    out.tactile_areas = {TactileArea::Thumb, TactileArea::Index, TactileArea::Middle, TactileArea::Ring,
                         TactileArea::Palm};
    out.tactile_area_sizes = {17, 17, 17, 17, 32};
    return out;
  }();
  return description;
}

std::unique_ptr<HandCore> make_core()
{
  static const ModelComposition composition{kGen2Composition.solver, kGen2Composition.hard_stiffness,
                                            kGen2Composition.actuator, kGen2Composition.default_stiffness,
                                            &test_layout};
  return HandCoreTestPeer::make(HandConfig{"ah2_no_such_iface", HandSide::Right, HandModel::Gen2}, composition);
}

void check_sizes(const HandState& state, const std::string& what)
{
  check(state.actuators.position_count.size() == 15 && state.actuators.velocity_rpm.size() == 15 &&
            state.actuators.current_mA.size() == 15,
        what + ": actuator arrays are 15");
  check(state.joints.position_rad.size() == 18 && state.joints.velocity_rad_s.size() == 18 &&
            state.joints.effort_Nm.size() == 18,
        what + ": joint arrays are 18");
  check(state.tactile.size() == 100, what + ": tactile holds 100");
  check(state.commanded.setpoint.size() == 15, what + ": setpoint is 15");
  check(state.commanded.target.empty(), what + ": Idle target is empty");
}

void test_state(HandCore& core)
{
  HandState fresh;
  core.state(fresh);
  check_sizes(fresh, "a default HandState");

  // Review Focus 2: an out built for another model takes this hand's sizes
  HandState other(get_description(HandModel::Gen2));
  core.state(other);
  check_sizes(other, "a Gen2 HandState");

  check_sizes(core.state(), "the value read");
  check_sizes(HandState(test_layout()), "HandState(description)");
}

// Review Focus 5: every Finger reads without throwing, the missing one empty
void test_missing_finger(HandCore& core)
{
  HandState state;
  core.state(state);
  bool readable = true;
  for (Finger finger : {Finger::Thumb, Finger::Index, Finger::Middle, Finger::Ring, Finger::Baby}) {
    try {
      for (std::int32_t taxel : state.tactile[finger]) (void)taxel;
    } catch (const Exception&) {
      readable = false;
    }
  }
  check(readable, "every Finger reads without throwing");
  check(state.tactile[Finger::Baby].size() == 0, "the baby area is empty");
  check(state.tactile[TactileArea::Palm].size() == 32, "the palm has 32");
  bool no_baby = true;
  for (Finger finger : core.description().joint_finger) no_baby = no_baby && finger != Finger::Baby;
  check(no_baby, "joint_finger has no Baby");
}

void test_diagnostics(HandCore& core)
{
  Diagnostics diagnostics;
  core.diagnostics(diagnostics);
  check(diagnostics.actuator_health.size() == 15, "actuator_health is 15");
  check(diagnostics.link_health.size() == 12, "link_health follows frame_names");
}

void test_command_lengths(HandCore& core)
{
  JointPositionCommand right(test_layout());
  check(right.target.size() == 14, "JointPositionCommand(description) is 14");
  check(core.set_command(right).code != error_code::kArrayLengthInvalid, "14 joint targets pass the length check");

  JointPositionCommand gen2(get_description(HandModel::Gen2));
  const Status joint = core.set_command(gen2);
  check(joint.code == error_code::kArrayLengthInvalid, "16 joint targets are E109");
  check(joint.message == "cannot set command: target has 16 values, expected 14", "joint length message");

  ActuatorEffortCommand effort(test_layout());
  check(effort.target.size() == 15, "ActuatorEffortCommand(description) is 15");
  check(core.set_command(effort).code != error_code::kArrayLengthInvalid, "15 actuator targets pass the length check");
  const Status actuator = core.set_command(ActuatorEffortCommand(get_description(HandModel::Gen2)));
  check(actuator.message == "cannot set command: target has 16 values, expected 15", "actuator length message");
}

void test_settings(HandCore& core)
{
  check(core.max_effort().size() == 15, "max_effort is 15");
  check(core.set_max_effort(std::vector<double>(15, 500.0)).ok(), "15 max effort values are accepted");
  check(core.max_effort() == std::vector<double>(15, 500.0), "the accepted max effort reads back");
  check(core.set_max_effort(std::vector<double>(16, 500.0)).code == error_code::kArrayLengthInvalid,
        "16 max effort values are E109");

  check(core.joint_impedance_config().stiffness.size() == 14, "the impedance stiffness is 14");
  check(core.set_controller_config(JointImpedanceConfig(test_layout())).ok(), "14 stiffness values are accepted");
  check(core.set_controller_config(JointImpedanceConfig(get_description(HandModel::Gen2))).code ==
            error_code::kArrayLengthInvalid,
        "16 stiffness values are E109");
}

}  // namespace

int main()
{
  std::unique_ptr<HandCore> core = make_core();
  test_state(*core);
  test_missing_finger(*core);
  test_diagnostics(*core);
  test_command_lengths(*core);
  test_settings(*core);
  core->close();
  if (g_failures == 0) {
    std::printf("test_layout_test: PASS\n");
  }
  return g_failures;
}
