// Purpose: the command to frames conversion and the FK joint fill of HandCore, on the host
//   JointPosition IK and FK round trip: a reachable pose in rad, command_to_frames (IK to encoder
//   count), fill_joint_state (FK), then the restored rad against the original, which checks the
//   index mapping and IK/FK agreement at once
//   Mask: an actuator with an error code or not enabled holds its position in CSP and gets 0 in CST
//   Effort clamp: +-max_effort, and max_effort 0 gives 0
// Not device in the loop, HandCore is constructed only and no socket is opened

#include <array>
#include <cmath>
#include <cstdio>

#include <aidin_hand2/types/command.hpp>
#include <aidin_hand2/types/config.hpp>

#include "hand_core/hand_core.hpp"

using namespace aidin_hand2;

namespace aidin_hand2::test
{
// Reaches the private conversion, a friend in hand_core.hpp
struct HandCoreTestPeer {
  static canfd::CommandFrames command_to_frames(
      HandCore& core, const HandCommand& command, const HandSnapshot& state,
      const ActuatorStatus& status, const ControllerConfig& config = ControllerConfig{})
  {
    return core.command_to_frames(command, config, state, status);
  }
  static void fill_joint_state(HandCore& core, HandSnapshot& state)
  {
    core.fill_joint_state(state);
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

HandConfig make_config()
{
  // Constructed only, never opened; Right has the identity CAN index order
  return HandConfig{"can0", HandSide::Right, HandModel::Gen2};
}

HandSnapshot healthy_state()
{
  return HandSnapshot{};
}

ActuatorStatus all_enabled_status()
{
  ActuatorStatus status{};
  status.enabled.fill(true);
  return status;
}

// Active joint index (16) to joint index (21): thumb q0..3, then q1..3 of each long finger
std::array<std::size_t, kActiveJointCount> active_to_joint_index()
{
  std::array<std::size_t, kActiveJointCount> map{};
  for (std::size_t i = 0; i < 4; ++i) map[i] = i;  // thumb
  for (std::size_t f = 0; f < 4; ++f) {
    const std::size_t active_base = 4 + 3 * f;
    const std::size_t joint_base  = 5 + 4 * f;
    for (std::size_t k = 0; k < 3; ++k) map[active_base + k] = joint_base + k;
  }
  return map;
}

// Test 1: JointPosition IK and FK round trip
void test_joint_position_roundtrip(HandCore& core)
{
  const auto map = active_to_joint_index();
  constexpr double kTolRad = 0.0175;  // about 1 deg

  double max_error = 0.0;
  int    compared  = 0;
  int    skipped   = 0;

  for (double encoder_scalar : {0.0, 800.0, 1600.0, 2400.0, 3200.0, 4000.0}) {
    // (a) reference encoder count, FK, active_ref in rad
    HandSnapshot s0 = healthy_state();
    s0.actuators.position_count.fill(encoder_scalar);
    HandCoreTestPeer::fill_joint_state(core, s0);

    std::array<double, kActiveJointCount> active_ref{};
    bool reachable = true;
    for (std::size_t k = 0; k < kActiveJointCount; ++k) {
      active_ref[k] = s0.joints.position_rad[map[k]];
      if (!std::isfinite(active_ref[k])) reachable = false;
    }
    if (!reachable) { ++skipped; continue; }  // a sample outside the LUT

    // (b) active_ref in rad, command_to_frames (IK), encoder_rt
    HandCommand command{};
    JointPositionTarget joint_position{};
    joint_position.target = active_ref;
    command.controller = joint_position;
    command.max_effort_pct.fill(30000.0);
    // The same command is repeated until the JointPositionController filter settles
    // The settled value falls short by up to the 0.05 deg deadband, 5% of the 1 deg tolerance
    canfd::CommandFrames frames{};
    for (int settle = 0; settle < 400; ++settle)
      frames = HandCoreTestPeer::command_to_frames(core, command, healthy_state(), all_enabled_status());

    // (c) encoder_rt, FK, active_rt in rad, compared with the original
    HandSnapshot s1 = healthy_state();
    for (std::size_t i = 0; i < kActuatorCount; ++i)
      s1.actuators.position_count[i] = static_cast<double>(frames.target_position[i]);
    HandCoreTestPeer::fill_joint_state(core, s1);

    for (std::size_t k = 0; k < kActiveJointCount; ++k) {
      const double rt = s1.joints.position_rad[map[k]];
      check(std::isfinite(rt), "roundtrip joint finite");
      const double error = std::fabs(rt - active_ref[k]);
      if (error > max_error) max_error = error;
      ++compared;
    }
  }

  std::printf("[roundtrip] compared %d joints (%d samples skipped), max|err| = %.5f rad (tol %.4f)\n",
              compared, skipped, max_error, kTolRad);
  check(compared > 0, "roundtrip has comparable samples");
  check(max_error < kTolRad, "roundtrip within tolerance");
}

// Test 2: mask
void test_fault_mask(HandCore& core)
{
  // CSP (ActuatorPosition): an actuator with an error code holds its position, the rest follow
  {
    HandSnapshot state = healthy_state();
    state.actuators.position_count[3] = 1234.0;
    ActuatorStatus status = all_enabled_status();
    status.error_code[3] = ActuatorErrorCode::OverCurrentError;
    HandCommand command{};
    ActuatorPositionTarget actuator_position{};
    actuator_position.target.fill(5000.0);
    command.controller = actuator_position;
    command.max_effort_pct.fill(500.0);
    const auto frames = HandCoreTestPeer::command_to_frames(core, command, state, status);
    check(frames.target_position[3] == 1234, "CSP faulted holds actual position");
    check(frames.target_position[0] == 5000, "CSP healthy follows target");
  }
  // CSP: an actuator not enabled holds its position
  {
    HandSnapshot state = healthy_state();
    state.actuators.position_count[5] = 777.0;
    ActuatorStatus status = all_enabled_status();
    status.enabled[5] = false;
    HandCommand command{};
    ActuatorPositionTarget actuator_position{};
    actuator_position.target.fill(5000.0);
    command.controller = actuator_position;
    const auto frames = HandCoreTestPeer::command_to_frames(core, command, state, status);
    check(frames.target_position[5] == 777, "CSP disabled holds actual position");
  }
  // CST (ActuatorEffort): an actuator with an error code gets 0 torque
  {
    HandSnapshot state = healthy_state();
    ActuatorStatus status = all_enabled_status();
    status.error_code[7] = ActuatorErrorCode::HallSensorError;
    HandCommand command{};
    ActuatorEffortTarget actuator_effort{};
    actuator_effort.target.fill(300.0);
    command.controller = actuator_effort;
    command.max_effort_pct.fill(500.0);
    const auto frames = HandCoreTestPeer::command_to_frames(core, command, state, status);
    check(frames.target_effort[7] == 0, "CST faulted zero torque");
    check(frames.target_effort[0] == 300, "CST healthy follows target");
  }
}

// Test 3: effort clamp
void test_effort_clamp(HandCore& core)
{
  HandSnapshot state = healthy_state();
  HandCommand command{};
  ActuatorEffortTarget actuator_effort{};
  actuator_effort.target = {10000.0, -10000.0, 300.0};  // the rest 0
  command.controller = actuator_effort;
  command.max_effort_pct = {500.0, 500.0, 0.0};  // the rest 0
  const auto frames = HandCoreTestPeer::command_to_frames(core, command, state, all_enabled_status());
  check(frames.target_effort[0] == 500, "effort clamps to +max_effort");
  check(frames.target_effort[1] == -500, "effort clamps to -max_effort");
  check(frames.target_effort[2] == 0, "max_effort=0 zeroes torque");
}

}  // namespace

int main()
{
  HandCore core(make_config());

  test_joint_position_roundtrip(core);
  test_fault_mask(core);
  test_effort_clamp(core);

  std::printf("command_to_frames test: %s\n", g_failures == 0 ? "OK" : "FAIL");
  return g_failures == 0 ? 0 : 1;
}
