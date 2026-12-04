// Purpose: the command input checks of HandCore and the [0, 2000] clamp of set_max_effort, black
// box on the host with no socket opened
//   is_command_valid: NaN and Inf dropped, ActuatorPosition outside int32 dropped, valid accepted
//   set_controller_config: NaN, Inf and negative filter values refused, joint impedance defaults
//   and range
//   set_max_effort: in range kept, negative to 0, above 2000 to 2000, NaN and Inf refused
//   max_effort() and the config getters: the defaults, then the last accepted value only
// Method: is_command_valid is reached through set_command, behind check_allowed(SetCommand)
// HandCoreTestPeer, a friend in hand_core.hpp, opens that gate with Running and homed
// set_max_effort and set_controller_config have no gate and are called as they are

#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <vector>

#include <aidin_hand2/types/command.hpp>
#include <aidin_hand2/types/config.hpp>
#include <aidin_hand2/types/error.hpp>

#include "hand_core/hand_core.hpp"
#include "hand_core/kinematics/kinematics.hpp"

using namespace aidin_hand2;

namespace aidin_hand2::test
{
// Exposes only what this file needs
struct HandCoreTestPeer {
  // Running and homed, the precondition of check_allowed(SetCommand), no socket touched
  static void open_command_gate(HandCore& core)
  {
    core.requested_lifecycle_.store(HandLifecycle::Running);
    core.lifecycle_.store(HandLifecycle::Running);
    core.homing_state_.store(HomingState::Succeeded);
  }
  // Back to Disconnected, so the destructor has nothing to stop
  static void disconnected(HandCore& core)
  {
    core.requested_lifecycle_.store(HandLifecycle::Disconnected);
    core.lifecycle_.store(HandLifecycle::Disconnected);
  }
};
}  // namespace aidin_hand2::test

namespace
{
using test::HandCoreTestPeer;

int g_failures = 0;

void check(bool ok, const char* what)
{
  if (!ok) { std::printf("  FAIL: %s\n", what); ++g_failures; }
}

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf = std::numeric_limits<double>::infinity();

HandConfig make_config()
{
  return HandConfig{"can0", HandSide::Right, HandModel::Gen2};  // constructed only, never opened
}

// Commands and configs sized for the model make_config() uses
const HandDescription& gen2() { return get_description(HandModel::Gen2); }

// set_controller_config and set_max_effort return a failed Status with this code
bool rejected(const Status& status, std::uint16_t code)
{
  return !status.ok() && status.code == code;
}

// set_command drops an invalid value with an ok Status and counts it in rejected_command_count
template <class Command>
bool dropped(HandCore& core, const Command& command)
{
  const std::uint64_t before = core.diagnostics().rejected_command_count;
  const Status status = core.set_command(command);
  return status.ok() && core.diagnostics().rejected_command_count == before + 1;
}

// Test 1: a valid command is accepted
void test_valid_commands_accepted(HandCore& core)
{
  {
    JointPositionCommand cmd(gen2());      // target 0
    check(core.set_command(cmd).ok(), "valid JointPosition accepted");
  }
  {
    JointImpedanceCommand cmd(gen2());     // target 0
    check(core.set_command(cmd).ok(), "valid JointImpedance accepted");
  }
  {
    ActuatorPositionCommand cmd(gen2());   // target 0, inside int32
    check(core.set_command(cmd).ok(), "valid ActuatorPosition accepted");
  }
  {
    ActuatorEffortCommand cmd(gen2());     // target 0
    check(core.set_command(cmd).ok(), "valid ActuatorEffort accepted");
  }
}

// Test 2: NaN and Inf are dropped
void test_non_finite_rejected(HandCore& core)
{
  {
    JointPositionCommand cmd(gen2());  cmd.target[0] = kNaN;
    check(dropped(core, cmd), "JointPosition NaN target rejected");
  }
  {
    JointPositionCommand cmd(gen2());  cmd.target[3] = kInf;
    check(dropped(core, cmd), "JointPosition Inf target rejected");
  }
  {
    JointImpedanceCommand cmd(gen2());  cmd.target[2] = kInf;
    check(dropped(core, cmd), "JointImpedance Inf target rejected");
  }
  {
    ActuatorPositionCommand cmd(gen2());  cmd.target[0] = kNaN;
    check(dropped(core, cmd), "ActuatorPosition NaN target rejected");
  }
  {
    ActuatorEffortCommand cmd(gen2());  cmd.target[4] = kInf;
    check(dropped(core, cmd), "ActuatorEffort Inf target rejected");
  }
}

// Test 3: set_controller_config, the joint position filter values are finite and not negative
void test_controller_config_filter_rejected(HandCore& core)
{
  constexpr std::uint16_t kInvalid = error_code::kJointPositionConfigInvalid;
  {
    JointPositionConfig config{};  config.cutoff_freq = kNaN;
    check(rejected(core.set_controller_config(config), kInvalid), "cutoff_freq NaN rejected");
  }
  {
    JointPositionConfig config{};  config.cutoff_freq = -1.0;
    check(rejected(core.set_controller_config(config), kInvalid), "cutoff_freq negative rejected");
  }
  {
    JointPositionConfig config{};  config.deadband = kInf;
    check(rejected(core.set_controller_config(config), kInvalid), "deadband Inf rejected");
  }
  {
    JointPositionConfig config{};  config.deadband = -1e-6;
    check(rejected(core.set_controller_config(config), kInvalid), "deadband negative rejected");
  }
  {
    JointPositionConfig config{};  // 0 turns that stage off and is accepted
    config.cutoff_freq = 0.0;
    config.deadband    = 0.0;
    check(core.set_controller_config(config).ok(), "zero cutoff_freq and deadband accepted");
  }
}

// Test 4: set_controller_config, the joint impedance defaults and range
// Defaults: stiffness 0.8, target filter on at 10 Hz
void test_joint_impedance_config(HandCore& core)
{
  const JointImpedanceConfig defaults(gen2());
  bool defaults_ok = defaults.filter_enabled && defaults.cutoff_freq == 10.0 && defaults.stiffness.size() == 16;
  for (const double stiffness : defaults.stiffness) defaults_ok = defaults_ok && stiffness == 0.8;
  check(defaults_ok, "joint impedance defaults");
  check(core.set_controller_config(JointImpedanceConfig(gen2())).ok(), "default config accepted");

  auto with = [](auto edit) {
    JointImpedanceConfig config(gen2());
    edit(config);
    return config;
  };
  using Gains = JointImpedanceConfig;
  constexpr std::uint16_t kStiffness = error_code::kImpedanceStiffnessInvalid;
  constexpr std::uint16_t kCutoff    = error_code::kImpedanceCutoffInvalid;
  check(rejected(core.set_controller_config(with([](Gains& g) { g.stiffness[3] = -0.1; })), kStiffness),
        "negative joint stiffness rejected");
  check(rejected(core.set_controller_config(with([](Gains& g) { g.stiffness[3] = 1.05; })), kStiffness),
        "joint stiffness above 1 rejected");
  check(rejected(core.set_controller_config(with([](Gains& g) { g.stiffness[1] = kInf; })), kStiffness),
        "infinite joint stiffness rejected");
  check(core.set_controller_config(with([](Gains& g) { g.stiffness.assign(g.stiffness.size(), 0.0); })).ok(),
        "zero joint stiffness accepted");
  check(core.set_controller_config(with([](Gains& g) { g.stiffness.assign(g.stiffness.size(), 1.0); })).ok(),
        "joint stiffness 1 accepted");
  check(rejected(core.set_controller_config(with([](Gains& g) { g.cutoff_freq = -1.0; })), kCutoff),
        "negative target cutoff rejected");
  check(rejected(core.set_controller_config(with([](Gains& g) { g.cutoff_freq = kNaN; })), kCutoff),
        "target cutoff NaN rejected");
}

// Test 5: ActuatorPosition outside int32 is dropped
void test_actuator_position_int32_range(HandCore& core)
{
  constexpr double kMax = static_cast<double>(std::numeric_limits<std::int32_t>::max());
  constexpr double kMin = static_cast<double>(std::numeric_limits<std::int32_t>::min());

  {
    ActuatorPositionCommand cmd(gen2());  cmd.target[0] = kMax + 1e9;  // above INT32_MAX
    check(dropped(core, cmd), "ActuatorPosition above int32 max rejected");
  }
  {
    ActuatorPositionCommand cmd(gen2());  cmd.target[7] = kMin - 1e9;  // below INT32_MIN
    check(dropped(core, cmd), "ActuatorPosition below int32 min rejected");
  }
  {
    ActuatorPositionCommand cmd(gen2());  cmd.target.assign(cmd.target.size(), kMax);  // INT32_MAX itself is accepted
    check(core.set_command(cmd).ok(), "ActuatorPosition at int32 max accepted");
  }
  {
    ActuatorPositionCommand cmd(gen2());  cmd.target.assign(cmd.target.size(), kMin);  // INT32_MIN itself is accepted
    check(core.set_command(cmd).ok(), "ActuatorPosition at int32 min accepted");
  }
}

// Test 6: set_max_effort clamps to [0, 2000]
void test_set_max_effort_clamp(HandCore& core)
{
  std::vector<double> limit(gen2().actuator_count, 1500.0);  // in range
  limit[0] = -100.0;   // clamped to 0
  limit[1] = 5000.0;   // clamped to 2000
  limit[2] = 0.0;      // lower bound
  limit[3] = 2000.0;   // upper bound

  check(core.set_max_effort(limit).ok(), "set_max_effort valid returns ok");

  const auto staged = core.max_effort();
  check(staged[0] == 0.0,    "negative max effort clamped to 0");
  check(staged[1] == 2000.0, "above-2000 max effort clamped to 2000");
  check(staged[2] == 0.0,    "max effort lower bound 0 kept");
  check(staged[3] == 2000.0, "max effort upper bound 2000 kept");
  check(staged[4] == 1500.0, "in-range max effort kept");

  // A NaN or Inf limit is refused before the clamp
  {
    std::vector<double> bad(gen2().actuator_count, 1000.0);  bad[0] = kNaN;
    check(rejected(core.set_max_effort(bad), error_code::kMaxEffortInvalid), "set_max_effort NaN rejected");
  }
  {
    std::vector<double> bad(gen2().actuator_count, 1000.0);  bad[2] = kInf;
    check(rejected(core.set_max_effort(bad), error_code::kMaxEffortInvalid), "set_max_effort Inf rejected");
  }
}

bool same_config(const JointPositionConfig& a, const JointPositionConfig& b)
{
  return a.filter_enabled == b.filter_enabled && a.cutoff_freq == b.cutoff_freq && a.deadband == b.deadband;
}

bool same_config(const JointImpedanceConfig& a, const JointImpedanceConfig& b)
{
  return a.stiffness == b.stiffness && a.filter_enabled == b.filter_enabled && a.cutoff_freq == b.cutoff_freq;
}

// Test 7: the getter defaults of a new core
void test_getter_defaults()
{
  const HandCore core(make_config());
  check(core.max_effort() == std::vector<double>(16, 1000.0), "default max effort is 1000 per actuator");
  check(same_config(core.joint_position_config(), JointPositionConfig{}), "default joint position config");
  check(same_config(core.joint_impedance_config(), JointImpedanceConfig(gen2())), "default joint impedance config");
}

// Test 8: a getter reads the last accepted value, a refused one leaves nothing
void test_getters_follow_accepted_values(HandCore& core)
{
  std::vector<double> limit(gen2().actuator_count, 700.0);
  limit[5] = 2500.0;  // 2000 after the clamp
  check(core.set_max_effort(limit).ok(), "max effort accepted");
  std::vector<double> bad(gen2().actuator_count, 300.0);  bad[0] = kNaN;
  check(rejected(core.set_max_effort(bad), error_code::kMaxEffortInvalid), "max effort NaN rejected");
  const auto read = core.max_effort();
  check(read[0] == 700.0 && read[5] == 2000.0, "max effort reads the clamped accepted value");

  JointPositionConfig position{};
  position.cutoff_freq = 25.0;
  check(core.set_controller_config(position).ok(), "joint position config accepted");
  JointPositionConfig bad_position = position;
  bad_position.deadband = -1.0;
  check(rejected(core.set_controller_config(bad_position), error_code::kJointPositionConfigInvalid),
        "joint position config out of range rejected");
  check(same_config(core.joint_position_config(), position), "joint position config reads the accepted value");

  JointImpedanceConfig impedance(gen2());
  impedance.stiffness[7] = 0.3;
  impedance.filter_enabled = false;
  check(core.set_controller_config(impedance).ok(), "joint impedance config accepted");
  JointImpedanceConfig bad_impedance = impedance;
  bad_impedance.stiffness[0] = 1.5;
  check(rejected(core.set_controller_config(bad_impedance), error_code::kImpedanceStiffnessInvalid),
        "joint impedance config out of range rejected");
  check(same_config(core.joint_impedance_config(), impedance), "joint impedance config reads the accepted value");
  check(same_config(core.joint_position_config(), position), "joint impedance config leaves the joint position config");
}

}  // namespace

int main()
{
  HandCore core(make_config());
  HandCoreTestPeer::open_command_gate(core);

  test_valid_commands_accepted(core);
  test_non_finite_rejected(core);
  test_controller_config_filter_rejected(core);
  test_joint_impedance_config(core);
  test_actuator_position_int32_range(core);
  test_set_max_effort_clamp(core);
  test_getter_defaults();
  test_getters_follow_accepted_values(core);

  HandCoreTestPeer::disconnected(core);
  if (g_failures == 0) std::printf("command_validators_test: PASS\n");
  else                 std::printf("command_validators_test: FAIL (%d)\n", g_failures);
  return g_failures;
}
