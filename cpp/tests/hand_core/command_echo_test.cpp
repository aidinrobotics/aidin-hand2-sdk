// 목적(Tier 1, HW 무관): HandState.commanded 를 채우는 규칙을 점검한다.
//   - Command 출처: controller_input 은 받은 명령의 target, controller_output 은 보낸 frame 의 setpoint.
//   - Internal·None 출처: 명령이 적용되지 않은 cycle 이다. controller_input_mode 는 명령 종류를
//     유지하고 controller_input 은 모두 NaN, controller_output_type 은 None 이고 controller_output 은 모두 NaN.
//   - Idle 은 target 이 없으므로 controller_input 이 NaN 이고, 적용되면 effort 0 setpoint 가 나온다.
// HandCore 는 만들지 않는다. fill_commanded() 는 static 이라 peer 로 바로 부른다.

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
  static void fill_commanded(CommandedState& echo, const HandCommand& command,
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
  JointPositionCommand command{};
  command.target.fill(value);
  HandCommand hand_command{};
  hand_command.controller = command;
  return hand_command;
}

HandCommand actuator_effort_command(double value)
{
  ActuatorEffortCommand command{};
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

// 적용된 cycle: 받은 명령의 target 과 보낸 setpoint 가 그대로 남는다
void test_applied()
{
  CommandedState echo{};
  HandCoreTestPeer::fill_commanded(echo, joint_position_command(0.3), position_frames(1234),
                                   CommandSource::Command);
  check(echo.selected_source == CommandSource::Command, "applied: selected_source");
  check(echo.controller_input_mode == CommandMode::JointPosition, "applied: controller_input_mode");
  check(echo.controller_input[0] == 0.3 && echo.controller_input[15] == 0.3,
        "applied: controller_input is the command's target");
  check(echo.controller_output_type == OutputType::ActuatorPosition, "applied: controller_output_type");
  check(echo.controller_output[0] == 1234.0 && echo.controller_output[15] == 1234.0,
        "applied: controller_output is the sent setpoint");
}

// effort 출력: type 이 ActuatorEffort 이고 값은 frame 의 target_effort
void test_applied_effort()
{
  CommandedState echo{};
  HandCoreTestPeer::fill_commanded(echo, actuator_effort_command(150.0), effort_frames(150),
                                   CommandSource::Command);
  check(echo.controller_input_mode == CommandMode::ActuatorEffort, "effort: controller_input_mode");
  check(echo.controller_input[0] == 150.0, "effort: controller_input is the command's target");
  check(echo.controller_output_type == OutputType::ActuatorEffort, "effort: controller_output_type");
  check(echo.controller_output[0] == 150.0, "effort: controller_output is the sent setpoint");
}

// 적용되지 않은 cycle: 명령 종류는 남고 값은 모두 NaN, output type 은 None
void test_not_applied(CommandSource source, const std::string& name)
{
  CommandedState echo{};
  HandCoreTestPeer::fill_commanded(echo, joint_position_command(0.3), position_frames(1234), source);
  check(echo.selected_source == source, name + ": selected_source");
  check(echo.controller_input_mode == CommandMode::JointPosition, name + ": controller_input_mode keeps the kind");
  check(all_nan(echo.controller_input), name + ": controller_input is NaN");
  check(echo.controller_output_type == OutputType::None, name + ": controller_output_type is None");
  check(all_nan(echo.controller_output), name + ": controller_output is NaN");
}

// 이전 cycle 의 값이 남지 않는다: 적용된 뒤 적용되지 않은 cycle 이 오면 NaN 으로 덮인다
void test_not_applied_after_applied()
{
  CommandedState echo{};
  HandCoreTestPeer::fill_commanded(echo, joint_position_command(0.3), position_frames(1234),
                                   CommandSource::Command);
  HandCoreTestPeer::fill_commanded(echo, joint_position_command(0.3), position_frames(1234),
                                   CommandSource::Internal);
  check(all_nan(echo.controller_input) && all_nan(echo.controller_output),
        "after applied: values are cleared");
  check(echo.controller_output_type == OutputType::None, "after applied: controller_output_type is None");
}

// Idle 이 적용되면 종류는 Idle, controller_input 은 NaN, setpoint 는 effort 0 이다
void test_idle_applied()
{
  CommandedState echo{};
  HandCommand command{};
  command.controller = Idle{};
  HandCoreTestPeer::fill_commanded(echo, command, effort_frames(0), CommandSource::Command);
  check(echo.controller_input_mode == CommandMode::Idle, "idle: controller_input_mode is Idle");
  check(all_nan(echo.controller_input), "idle: controller_input is NaN");
  check(echo.controller_output_type == OutputType::ActuatorEffort, "idle: controller_output_type is effort");
  check(echo.controller_output[0] == 0.0, "idle: controller_output is effort 0");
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
