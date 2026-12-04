// Purpose: the rules that fill HandState.commanded, no hardware
//   Command source: target is the received command's target, setpoint the sent frame's setpoint
//   Internal and None sources: a cycle the command did not apply, command_mode keeps the kind,
//   target and setpoint are all NaN and setpoint_mode is None
//   Idle has a NaN target, and once applied its setpoint is effort 0
// No HandCore is built, fill_commanded() is static and the peer calls it directly

#include <array>
#include <cmath>
#include <cstdio>
#include <string>

#include <aidin_hand2/types/command.hpp>
#include <aidin_hand2/types/state.hpp>

#include "hand_core/comms/canfd/protocol.hpp"
#include "hand_core/hand_core.hpp"

using namespace aidin_hand2;

namespace aidin_hand2::test
{
struct HandCoreTestPeer {
  static void fill_commanded(CommandedSnapshot& echo, const HandCommand& command,
                             const canfd::CommandFrames& frames, CommandSource source)
  {
    HandCore::fill_commanded(echo, command, frames, source);
  }
};
}  // namespace aidin_hand2::test

namespace
{
using test::HandCoreTestPeer;

int g_failures = 0;

void check(bool ok, const std::string& what)
{
  if (!ok) { std::printf("  FAIL: %s\n", what.c_str()); ++g_failures; }
}

HandCommand joint_position_command(double value)
{
  JointPositionTarget command{};
  command.target.fill(value);
  HandCommand hand_command{};
  hand_command.controller = command;
  return hand_command;
}

HandCommand actuator_effort_command(double value)
{
  ActuatorEffortTarget command{};
  command.target.fill(value);
  HandCommand hand_command{};
  hand_command.controller = command;
  return hand_command;
}

canfd::CommandFrames position_frames(std::int32_t count)
{
  canfd::CommandFrames frames{};
  frames.mode_of_operation.fill(canfd::mode_of_operation::kCSP);
  frames.target_position.fill(count);
  return frames;
}

canfd::CommandFrames effort_frames(std::int16_t effort)
{
  canfd::CommandFrames frames{};
  frames.mode_of_operation.fill(canfd::mode_of_operation::kCST);
  frames.target_effort.fill(effort);
  return frames;
}

bool all_nan(const std::array<double, kActuatorCount>& values)
{
  for (double value : values) {
    if (!std::isnan(value)) return false;
  }
  return true;
}

// An applied cycle keeps the received target and the sent setpoint
void test_applied()
{
  CommandedSnapshot echo{};
  HandCoreTestPeer::fill_commanded(echo, joint_position_command(0.3), position_frames(1234),
                                   CommandSource::Command);
  check(echo.source == CommandSource::Command, "applied: source");
  check(echo.command_mode == CommandMode::JointPosition, "applied: command_mode");
  check(echo.target[0] == 0.3 && echo.target[15] == 0.3, "applied: target is the command's target");
  check(echo.setpoint_mode == SetpointMode::ActuatorPosition, "applied: setpoint_mode");
  check(echo.setpoint[0] == 1234.0 && echo.setpoint[15] == 1234.0, "applied: setpoint is the sent setpoint");
}

// An effort setpoint has setpoint_mode ActuatorEffort and the frame's target_effort
void test_applied_effort()
{
  CommandedSnapshot echo{};
  HandCoreTestPeer::fill_commanded(echo, actuator_effort_command(150.0), effort_frames(150),
                                   CommandSource::Command);
  check(echo.command_mode == CommandMode::ActuatorEffort, "effort: command_mode");
  check(echo.target[0] == 150.0, "effort: target is the command's target");
  check(echo.setpoint_mode == SetpointMode::ActuatorEffort, "effort: setpoint_mode");
  check(echo.setpoint[0] == 150.0, "effort: setpoint is the sent setpoint");
}

// A cycle not applied keeps the command kind, every value NaN and setpoint_mode None
void test_not_applied(CommandSource source, const std::string& name)
{
  CommandedSnapshot echo{};
  HandCoreTestPeer::fill_commanded(echo, joint_position_command(0.3), position_frames(1234), source);
  check(echo.source == source, name + ": source");
  check(echo.command_mode == CommandMode::JointPosition, name + ": command_mode keeps the kind");
  check(all_nan(echo.target), name + ": target is NaN");
  check(echo.setpoint_mode == SetpointMode::None, name + ": setpoint_mode is None");
  check(all_nan(echo.setpoint), name + ": setpoint is NaN");
}

// Nothing of the previous cycle remains, a cycle not applied after an applied one reads NaN
void test_not_applied_after_applied()
{
  CommandedSnapshot echo{};
  HandCoreTestPeer::fill_commanded(echo, joint_position_command(0.3), position_frames(1234),
                                   CommandSource::Command);
  HandCoreTestPeer::fill_commanded(echo, joint_position_command(0.3), position_frames(1234),
                                   CommandSource::Internal);
  check(all_nan(echo.target) && all_nan(echo.setpoint), "after applied: values are cleared");
  check(echo.setpoint_mode == SetpointMode::None, "after applied: setpoint_mode is None");
}

// An applied Idle has command_mode Idle, a NaN target and an effort 0 setpoint
void test_idle_applied()
{
  CommandedSnapshot echo{};
  HandCommand command{};
  command.controller = Idle{};
  HandCoreTestPeer::fill_commanded(echo, command, effort_frames(0), CommandSource::Command);
  check(echo.command_mode == CommandMode::Idle, "idle: command_mode is Idle");
  check(all_nan(echo.target), "idle: target is NaN");
  check(echo.setpoint_mode == SetpointMode::ActuatorEffort, "idle: setpoint_mode is effort");
  check(echo.setpoint[0] == 0.0, "idle: setpoint is effort 0");
}
}  // namespace

int main()
{
  test_applied();
  test_applied_effort();
  test_not_applied(CommandSource::Internal, "internal");
  test_not_applied(CommandSource::None, "none");
  test_not_applied_after_applied();
  test_idle_applied();

  if (g_failures == 0) std::printf("command_echo: all checks passed\n");
  return g_failures == 0 ? 0 : 1;
}
