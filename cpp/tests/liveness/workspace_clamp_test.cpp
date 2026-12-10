// set_command() clamps a joint target as clamp() does with the mode set_workspace_clamp() last accepted

#include <chrono>
#include <cstdio>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <aidin_hand2/aidin_hand2.hpp>

#include "hand_core/hand_core.hpp"
#include "tests/liveness/mock_transport.hpp"

namespace aidin_hand2::test
{
// The mock drives never complete a homing
struct HandCoreTestPeer {
  static void mark_homed(HandCore& core) { core.homing_state_.store(HomingState::Succeeded); }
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

constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;

// Whether the state echo shows mode within 50 ms, state left at the last read
bool read_until(HandCore& core, HandState& state, CommandMode mode)
{
  for (int attempt = 0; attempt < 50; ++attempt) {
    core.state(state);
    if (state.commanded.command_mode == mode) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  return false;
}

// Index and thumb outside their boundary, where the two modes give different pairs
template <class Command>
Command outside_target(const HandDescription& description)
{
  Command command(description);
  command.target[1] = 30.0 * kDeg2Rad;   // thumb flexion
  command.target[2] = 50.0 * kDeg2Rad;   // thumb abduction
  command.target[4] = 25.0 * kDeg2Rad;   // index abduction
  command.target[5] = 90.0 * kDeg2Rad;   // index flexion
  return command;
}

template <class Command>
void check_echo(HandCore& core, CommandMode command_mode, WorkspaceClamp expected_mode, const std::string& name)
{
  const HandDescription& description = core.description();
  const Command sent = outside_target<Command>(description);
  Command expected = sent;
  expected.clamp(description, expected_mode);

  check(core.set_command(sent).ok(), name + ": set_command() is accepted");
  HandState state(description);
  check(read_until(core, state, command_mode), name + ": the command shows in the echo");
  check(state.commanded.target == expected.target, name + ": the echo is clamp() with " + to_string(expected_mode));
}

// The mode set before connect() holds for both joint commands
void test_mode(const HandConfig& config, std::optional<WorkspaceClamp> mode, WorkspaceClamp expected_mode,
               const std::string& name)
{
  mock::set_mode(mock::Mode::Drives);
  HandCore core(config);
  if (mode) check(core.set_workspace_clamp(*mode).ok(), name + ": set_workspace_clamp() before connect()");
  const Status connected = core.connect();
  const Status running = connected.ok() ? core.run() : connected;
  check(running.ok(), name + ": connect() and run() on the mock drives: " + running.message);
  if (running.ok()) {
    HandCoreTestPeer::mark_homed(core);
    check_echo<JointPositionCommand>(core, CommandMode::JointPosition, expected_mode, name + " joint position");
    check_echo<JointImpedanceCommand>(core, CommandMode::JointImpedance, expected_mode, name + " joint impedance");
    (void)core.stop();
  }
  core.close();
}

// A mode set while running applies from the next set_command()
void test_switch_while_running(const HandConfig& config)
{
  mock::set_mode(mock::Mode::Drives);
  HandCore core(config);
  const Status connected = core.connect();
  const Status running = connected.ok() ? core.run() : connected;
  check(running.ok(), "switch: connect() and run() on the mock drives: " + running.message);
  if (running.ok()) {
    HandCoreTestPeer::mark_homed(core);
    check_echo<JointPositionCommand>(core, CommandMode::JointPosition, WorkspaceClamp::Nearest, "switch before");
    check(core.set_workspace_clamp(WorkspaceClamp::PreserveFlexion).ok(), "switch: set_workspace_clamp() while running");
    check_echo<JointImpedanceCommand>(core, CommandMode::JointImpedance, WorkspaceClamp::PreserveFlexion,
                                      "switch after");
    (void)core.stop();
  }
  core.close();
}

// Default, accepted and refused values, and the refusal after close()
void test_setting(const HandConfig& config)
{
  HandCore core(config);
  check(core.workspace_clamp() == WorkspaceClamp::Nearest, "the default mode is nearest");
  check(core.set_workspace_clamp(WorkspaceClamp::PreserveFlexion).ok(), "preserve_flexion is accepted");
  check(core.workspace_clamp() == WorkspaceClamp::PreserveFlexion, "workspace_clamp() reads preserve_flexion");

  const Status invalid = core.set_workspace_clamp(static_cast<WorkspaceClamp>(7));
  check(invalid.code == error_code::kWorkspaceClampInvalid, "an unknown mode is refused with E113");
  check(core.workspace_clamp() == WorkspaceClamp::PreserveFlexion, "a refused mode leaves the mode as it was");

  core.close();
  const Status closed = core.set_workspace_clamp(WorkspaceClamp::Nearest);
  check(closed.code == error_code::kHandDestroyed, "set_workspace_clamp() after close() is refused with E207");
}

// The two modes differ on the test target, so that the echo tells them apart
void test_modes_differ()
{
  const HandDescription& description = get_description(HandModel::Gen2);
  JointPositionCommand preserved = outside_target<JointPositionCommand>(description);
  JointPositionCommand nearest = preserved;
  preserved.clamp(description, WorkspaceClamp::PreserveFlexion);
  nearest.clamp(description, WorkspaceClamp::Nearest);
  check(preserved.target != nearest.target, "the two modes clamp the test target differently");
}

}  // namespace

int main()
{
  test_modes_differ();

  HandConfig config{"mock0", HandSide::Left, HandModel::Gen2};
  config.auto_home = false;
  test_setting(config);
  test_mode(config, std::nullopt, WorkspaceClamp::Nearest, "default");
  test_mode(config, WorkspaceClamp::PreserveFlexion, WorkspaceClamp::PreserveFlexion, "preserve_flexion");
  test_mode(config, WorkspaceClamp::Nearest, WorkspaceClamp::Nearest, "nearest");
  test_switch_while_running(config);

  if (g_failures == 0) {
    std::printf("workspace_clamp_test: PASS\n");
  }
  return g_failures;
}
