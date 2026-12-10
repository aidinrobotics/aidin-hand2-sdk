// JointPositionController: the target filter, reset() and the kMinTargetCount floor
// A sent angle is an integer count match against a frame from the same IK

#include <array>
#include <cmath>
#include <cstdio>
#include <cstdint>

#include <aidin_hand2/types/config.hpp>        // JointPositionConfig

#include "hand_core/comms/canfd/protocol.hpp"  // CommandFrames, mode_of_operation::kCSP
#include "hand_core/controllers/joint_position_controller.hpp"
#include "types/hand_command.hpp"              // JointPositionTarget
#include "types/hand_snapshot.hpp"             // HandSnapshot
#include "types/capacity.hpp"                  // kActuatorCount, kActiveJointCount
#include "hand_core/kinematics/gen2/kinematics.hpp"
#include "types/actuator_constants.hpp"        // kMinTargetCount

using namespace aidin_hand2;

namespace
{
int g_failures = 0;

void check(bool ok, const char* what)
{
  if (!ok) { std::printf("  FAIL: %s\n", what); ++g_failures; }
}

// The real control period, which the filter coefficients depend on
constexpr long kPeriodNs = 2'000'000;  // 500 Hz

const kinematics::Solver& kGen2 = kinematics::gen2::kSolver;

// The default config and its deadband
const JointPositionConfig kConfig{};
const double kDeadbandRad = kConfig.deadband;

// Active joint index (16) to joint index (21), skipping each finger's passive q4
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

// A reachable active joint target: a uniform encoder count, FK, active joints in rad
std::array<double, kActiveJointCount> active_from_uniform_encoder(double encoder_scalar)
{
  const auto map = active_to_joint_index();
  std::array<int, kinematics::ACTUATOR_NUM> encoder{};
  encoder.fill(static_cast<int>(encoder_scalar));
  std::array<double, kinematics::JOINT_NUM> joint{};
  std::array<double, kinematics::TASK_NUM>  task{};
  kGen2.fk_actuator_to_joint(encoder, joint, task);
  std::array<double, kActiveJointCount> active{};
  for (std::size_t k = 0; k < kActiveJointCount; ++k) active[k] = joint[map[k]];
  return active;
}

// The uniform encoder pose as the measured state, the seed on re-entry
HandSnapshot state_from_uniform_encoder(double encoder_scalar)
{
  std::array<int, kinematics::ACTUATOR_NUM> encoder{};
  encoder.fill(static_cast<int>(encoder_scalar));
  std::array<double, kinematics::JOINT_NUM> joint{};
  std::array<double, kinematics::TASK_NUM>  task{};
  kGen2.fk_actuator_to_joint(encoder, joint, task);
  HandSnapshot state{};
  state.joints.position_rad = joint;
  return state;
}

bool same_positions(const canfd::CommandFrames& a, const canfd::CommandFrames& b)
{
  for (std::size_t i = 0; i < kActuatorCount; ++i)
    if (a.target_position[i] != b.target_position[i]) return false;
  return true;
}

bool all_csp(const canfd::CommandFrames& f)
{
  for (std::size_t i = 0; i < kActuatorCount; ++i)
    if (f.mode_of_operation[i] != canfd::mode_of_operation::kCSP) return false;
  return true;
}

// The given joint angles through IK alone, the frame a fully settled filter gives
canfd::CommandFrames frames_of(const std::array<double, kActiveJointCount>& joint_rad)
{
  std::array<int, kActuatorCount> cnt{};
  kGen2.ik_joint_to_actuator(joint_rad, cnt);
  canfd::CommandFrames frames{};
  for (std::size_t i = 0; i < kActuatorCount; ++i) {
    frames.mode_of_operation[i] = canfd::mode_of_operation::kCSP;
    frames.target_position[i]   = static_cast<std::int32_t>(cnt[i]);
  }
  return frames;
}

// Deadband result per joint: the new pose past the threshold, the old one within it
std::array<double, kActiveJointCount> settled(
    const std::array<double, kActiveJointCount>& from,
    const std::array<double, kActiveJointCount>& to)
{
  std::array<double, kActiveJointCount> out{};
  for (std::size_t j = 0; j < kActiveJointCount; ++j) {
    out[j] = (std::abs(to[j] - from[j]) >= kDeadbandRad) ? to[j] : from[j];
  }
  return out;
}

// n cycles with the target held
canfd::CommandFrames drive(controllers::JointPositionController& c,
                           const std::array<double, kActiveJointCount>& target,
                           const HandSnapshot& state, int cycles,
                           const JointPositionConfig& config = kConfig)
{
  JointPositionTarget cmd{};
  cmd.target = target;
  canfd::CommandFrames frames{};
  for (int n = 0; n < cycles; ++n) c.compute(cmd, config, state, frames);
  return frames;
}

void test_lowpass_converges()
{
  const auto A = active_from_uniform_encoder(0.0);
  const auto B = active_from_uniform_encoder(4000.0);
  const HandSnapshot at_a = state_from_uniform_encoder(0.0);

  const canfd::CommandFrames jump = frames_of(B);
  check(!same_positions(frames_of(A), jump), "fixture: A and B give distinct counts");

  controllers::JointPositionController controller(kPeriodNs, kGen2);

  // Cycle 1 seeds from the measured pose A and moves one step, no jump
  const canfd::CommandFrames f1 = drive(controller, B, at_a, 1);
  check(!same_positions(f1, jump), "cycle 1 does not jump to the target");
  check(!same_positions(f1, frames_of(A)), "cycle 1 does not stay at the start either");
  check(all_csp(f1), "sent in CSP");

  // Enough cycles settle on the target, the move being past the threshold
  const canfd::CommandFrames fn = drive(controller, B, at_a, 400);
  check(same_positions(fn, frames_of(settled(A, B))), "settles after enough cycles");
  check(same_positions(fn, jump), "the settled value is the target, no steady offset");
}

// Send-on-delta: ignored within the threshold, the target as is past it
void test_deadband()
{
  const auto B = active_from_uniform_encoder(4000.0);
  const HandSnapshot at_a = state_from_uniform_encoder(0.0);

  controllers::JointPositionController controller(kPeriodNs, kGen2);
  const canfd::CommandFrames base = drive(controller, B, at_a, 400);  // settled on B

  // (a) a wiggle within the threshold, 0.4 deadband, leaves the output alone
  auto wiggle = B;
  for (double& v : wiggle) v -= 0.4 * kDeadbandRad;
  const canfd::CommandFrames held = drive(controller, wiggle, at_a, 50);
  check(same_positions(held, base), "a change within the threshold leaves the output alone");

  // (b) a change past the threshold, 2 deadband, takes the target as is
  auto forward = B;
  for (double& v : forward) v += 2.0 * kDeadbandRad;
  const canfd::CommandFrames moved = drive(controller, forward, at_a, 400);
  check(!same_positions(moved, base), "a change past the threshold passes");
  check(same_positions(moved, frames_of(forward)), "past the threshold it settles on the target as is");
}

void test_reset_seeds_from_measured()
{
  const auto A = active_from_uniform_encoder(0.0);     // target that leaves the stale state
  const auto B = active_from_uniform_encoder(4000.0);  // new target
  const HandSnapshot at_a = state_from_uniform_encoder(0.0);
  const HandSnapshot at_c = state_from_uniform_encoder(2000.0);

  controllers::JointPositionController controller(kPeriodNs, kGen2);
  drive(controller, A, at_a, 400);  // settled on A, the stale state

  controller.reset();
  const canfd::CommandFrames f = drive(controller, B, at_c, 1);
  check(!same_positions(f, frames_of(B)), "the first cycle after reset does not jump to the target either");

  // Control: without reset the first cycle starts from the stale A
  controllers::JointPositionController control(kPeriodNs, kGen2);
  drive(control, A, at_a, 400);
  const canfd::CommandFrames g = drive(control, B, at_c, 1);
  check(!same_positions(f, g), "reset changes where the first cycle starts (measured pose, not stale)");
}

// Both stages bypassed, the target sent as is
void test_filter_disabled()
{
  const auto B = active_from_uniform_encoder(4000.0);
  const HandSnapshot at_a = state_from_uniform_encoder(0.0);

  JointPositionConfig off{};
  off.filter_enabled = false;

  controllers::JointPositionController controller(kPeriodNs, kGen2);
  const canfd::CommandFrames f1 = drive(controller, B, at_a, 1, off);
  check(same_positions(f1, frames_of(B)), "the target passes as is on the first cycle");
  check(all_csp(f1), "sent in CSP");

  // Turned back on, it continues from the target it was at, no jump
  const canfd::CommandFrames f2 = drive(controller, B, at_a, 1);
  check(same_positions(f2, frames_of(B)), "with the filter back on it stays on the target it reached");
}

// The hard stop pose is sent at kMinTargetCount on every actuator
void test_floor_off_hard_stop()
{
  const auto A = active_from_uniform_encoder(0.0);
  const HandSnapshot at_a = state_from_uniform_encoder(0.0);

  JointPositionConfig off{};
  off.filter_enabled = false;

  controllers::JointPositionController controller(kPeriodNs, kGen2);
  const canfd::CommandFrames f = drive(controller, A, at_a, 1, off);
  bool all_raised = true;
  for (std::size_t i = 0; i < kActuatorCount; ++i) {
    if (f.target_position[i] != kMinTargetCount) all_raised = false;
  }
  check(all_raised, "a target on the hard stop is sent at kMinTargetCount");
}

}  // namespace

int main()
{
  test_lowpass_converges();
  test_deadband();
  test_reset_seeds_from_measured();
  test_filter_disabled();
  test_floor_off_hard_stop();

  if (g_failures == 0) std::printf("joint_position_controller_test: PASS\n");
  return g_failures;
}
