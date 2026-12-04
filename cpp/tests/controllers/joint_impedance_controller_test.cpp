// Purpose: the joint space impedance controller, on the host with no hardware
//   1) Joint torque to actuator effort: the Jacobian transpose, the 2-rod pairs, long finger j3 on
//      d3 only
//   2) Joint impedance torque: the stiffness term and the damping term from the inertia at the pose
//   3) compute(): from FK angles and rpm to the frame, the clamp, a NaN pose, the home pose, the
//      target filter and velocity limit, the stiffness ramp and the hard stop margin
// Expected values are from Gen2 kinematics at the reference pose (thumb 20/20/0/20 deg, long
// fingers 0/20/20 deg)
// For the same torque Gen2B doubles the effort of the thumb d1 d2 pair, whose hard stiffness is 1/4

#include <array>
#include <cmath>
#include <cstdio>

#include <aidin_hand2/types/command.hpp>
#include <aidin_hand2/types/config.hpp>
#include <aidin_hand2/types/description.hpp>
#include <aidin_hand2/types/state.hpp>

#include "hand_core/comms/canfd/protocol.hpp"
#include "hand_core/controllers/joint_impedance_controller.hpp"
#include "hand_core/model/model_composition.hpp"

using namespace aidin_hand2;

namespace
{
int g_failures = 0;

void check(bool ok, const char* what)
{
  if (!ok) { std::printf("  FAIL: %s\n", what); ++g_failures; }
}

constexpr double kDeg = 3.14159265358979323846 / 180.0;
constexpr double kCountPerRad = 1024.0 / (2.0 * 3.14159265358979323846);
constexpr double kRatedMotorTorqueNm = 3.62e-3 * 0.4;
constexpr long kPeriodNs = 2'000'000;  // 500 Hz

using Config = JointImpedanceSettings;
using Active = std::array<double, kActiveJointCount>;

// Every expected number is Gen2's
const ModelComposition& kGen2  = kGen2Composition;
const ModelComposition& kGen2B = kGen2BComposition;

// Thumb q0..q3, then q1..q3 of each long finger, in deg
Active pose_deg(std::array<double, 4> thumb, std::array<double, 3> finger)
{
  Active q{};
  for (std::size_t k = 0; k < 4; ++k) q[k] = thumb[k] * kDeg;
  for (std::size_t f = 0; f < 4; ++f) {
    for (std::size_t k = 0; k < 3; ++k) q[4 + 3 * f + k] = finger[k] * kDeg;
  }
  return q;
}

// Reference pose
Active reference_pose() { return pose_deg({20, 20, 0, 20}, {0, 20, 20}); }

struct Jacobians {
  controllers::JointJacobian joint_per_count{};
  controllers::JointJacobian count_per_joint{};
};

Jacobians jacobians_at(const ModelComposition& model, const Active& q)
{
  Jacobians j{};
  model.solver.jacobian_actuator_to_joint(q, j.joint_per_count);
  model.solver.jacobian_joint_to_actuator(q, j.count_per_joint);
  return j;
}

// Torque on one joint only
Active torque_on(std::size_t joint, double torque)
{
  Active tau{};
  tau[joint] = torque;
  return tau;
}

// An actuator not in expected must be 0
bool efforts_are(const std::array<double, kActuatorCount>& effort,
                 std::initializer_list<std::pair<std::size_t, double>> expected)
{
  std::array<bool, kActuatorCount> listed{};
  for (const auto& [i, value] : expected) {
    listed[i] = true;
    if (std::abs(effort[i] - value) > 0.05) return false;
  }
  for (std::size_t i = 0; i < kActuatorCount; ++i) {
    if (!listed[i] && std::abs(effort[i]) > 0.01) return false;
  }
  return true;
}

// Test 1: joint torque to actuator effort, s the effort factor of the thumb d1 d2 pair
// (Gen2 1, Gen2B 2)
void test_joint_torque_to_effort(const ModelComposition& model, double s)
{
  const Jacobians j = jacobians_at(model, reference_pose());
  auto effort = [&](std::size_t joint, double k) {
    return controllers::joint_torque_to_effort(model.actuator, torque_on(joint, k * kDeg), j.joint_per_count);
  };
  check(efforts_are(effort(0, 27), {{0, 319.57}}), "thumb j0 1 deg at K 27");
  check(efforts_are(effort(1, 90), {{1, 323.94 * s}, {2, 323.94 * s}}), "thumb j1 is the common mode of d1 d2");
  check(efforts_are(effort(2, 24), {{1, -248.06 * s}, {2, 248.06 * s}}), "thumb j2 is the differential mode of d1 d2");
  check(efforts_are(effort(3, 5), {{3, 82.76}}), "thumb j3 1 deg at K 5");
  check(efforts_are(effort(4, 3.75), {{4, 77.52}, {5, -77.52}}), "index j1 is the differential mode");
  check(efforts_are(effort(5, 22.5), {{4, 186.75}, {5, 186.75}}), "index j2 is the common mode");
  // No reaction share of the d3 link goes to d1 d2, j2 holds it with its own stiffness
  check(efforts_are(effort(6, 6.75), {{6, 151.90}}), "index j3 drives d3 only");

  // Thumb q2 at 20 deg: the two rod shares split, and the j1 torque still lands on j1 only
  const Jacobians tilted = jacobians_at(model, pose_deg({20, 20, 20, 20}, {0, 20, 20}));
  const auto split = controllers::joint_torque_to_effort(model.actuator, torque_on(1, 90 * kDeg), tilted.joint_per_count);
  check(efforts_are(split, {{1, 308.99 * s}, {2, 373.60 * s}}), "thumb j1 at j2 20 deg splits 308.99 / 373.60 (x2 on Gen2B)");
  Active back{};
  for (std::size_t q = 0; q < kActiveJointCount; ++q) {
    for (std::size_t i = 0; i < kActuatorCount; ++i) {
      back[q] += tilted.count_per_joint[i * kActiveJointCount + q] / kCountPerRad * split[i] / 1000.0 * kRatedMotorTorqueNm;
    }
  }
  check(std::abs(back[1] - 90 * kDeg) < 1e-4, "the efforts give back the j1 torque");
  check(std::abs(back[2]) < 1e-6, "no torque leaks to j2");
}

// Test 2: joint impedance torque
void test_joint_impedance_torque()
{
  const Active q = reference_pose();
  const Jacobians j = jacobians_at(kGen2, q);
  const auto& hard     = kGen2.hard_stiffness;
  const auto& actuator = kGen2.actuator;
  Config config{};
  config.stiffness.fill(0.0);
  config.stiffness[0] = 1.0;

  // Thumb j0 stiffness 1 is the hard 27.4 N m/rad
  Active target = q;
  target[0] += 1.0 * kDeg;
  const Active still{};
  const Active spring = controllers::joint_impedance_torque(hard, actuator,target, q, still, config.stiffness, j.count_per_joint);
  bool others_zero = true;
  for (std::size_t k = 1; k < kActiveJointCount; ++k) others_zero = others_zero && spring[k] == 0.0;
  check(std::abs(spring[0] - 0.478220) < 1e-6 && others_zero, "stiffness 1 is the hard stiffness times the joint error");

  Config middle = config;
  middle.stiffness[0] = 0.5;
  check(std::abs(controllers::joint_impedance_torque(hard, actuator,target, q, still, middle.stiffness, j.count_per_joint)[0] -
                 0.239110) < 1e-6,
        "stiffness scales the hard stiffness linearly");

  // q0 velocity 0.61698 rad/s is d0 at 6000 rpm, inertia 1018.4^2 x 3.3e-9 = 3.4224e-3 kg m^2
  // Thumb j0 has a fixed damping ratio of 0.62, D = 0.37972
  Active moving{};
  moving[0] = 0.61698;
  const Active damped = controllers::joint_impedance_torque(hard, actuator,q, q, moving, config.stiffness, j.count_per_joint);
  check(std::abs(damped[0] - (-0.234279)) < 1e-4, "thumb j0 damping ratio is 0.62");

  Config soft = config;
  soft.stiffness[0] = 0.0;
  check(controllers::joint_impedance_torque(hard, actuator,q, q, moving, soft.stiffness, j.count_per_joint)[0] == 0.0,
        "no stiffness, no damping");

  // Gen2B thumb j1 hard is 15 N m/rad (1/4 of Gen2's 60), 0.261799 for a 1 deg error
  Config thumb_j1{};
  thumb_j1.stiffness.fill(0.0);
  thumb_j1.stiffness[1] = 1.0;
  Active j1_target = q;
  j1_target[1] += 1.0 * kDeg;
  const Jacobians jb = jacobians_at(kGen2B, q);
  check(std::abs(controllers::joint_impedance_torque(kGen2B.hard_stiffness, kGen2B.actuator, j1_target, q, still,
                                                     thumb_j1.stiffness, jb.count_per_joint)[1] - 0.261799) < 1e-6,
        "Gen2B thumb j1 stiffness 1 is 15 N m/rad");
  check(std::abs(controllers::joint_impedance_torque(hard, actuator,j1_target, q, still, thumb_j1.stiffness,
                                                     j.count_per_joint)[1] - 1.047198) < 1e-6,
        "Gen2 thumb j1 stiffness 1 is 60 N m/rad");

  // Long finger j3 hard keeps the motor side stiffness 3.62e-5 N m/rad: middle j3 (9) has J^-1 536
  // at (0, 20, 20), 10.40 N m/rad, and at (0, 80, 0) J^-1 744 stops at the cap 652, 15.39 N m/rad
  Config j3{};
  j3.stiffness.fill(0.0);
  j3.stiffness[9] = 1.0;
  Active bent = q;
  bent[9] += 1.0 * kDeg;
  check(std::abs(controllers::joint_impedance_torque(hard, actuator,bent, q, still, j3.stiffness, j.count_per_joint)[9] - 0.18151) <
            1e-3,
        "long finger j3 stiffness 1 holds the motor-side stiffness at (0, 20, 20)");
  const Active flexed = pose_deg({20, 20, 0, 20}, {0, 80, 0});
  Active flexed_target = flexed;
  flexed_target[9] += 1.0 * kDeg;
  const Jacobians at_flexed = jacobians_at(kGen2, flexed);
  check(std::abs(controllers::joint_impedance_torque(hard, actuator,flexed_target, flexed, still, j3.stiffness,
                                                     at_flexed.count_per_joint)[9] -
                 0.26859) < 1e-4,
        "long finger j3 hard stiffness stops at the cap");
}

// The count in the actuators and its FK in the joints, the same path as the real loop
HandSnapshot state_from_counts(const std::array<int, kActuatorCount>& count)
{
  HandSnapshot state{};
  for (std::size_t i = 0; i < kActuatorCount; ++i) state.actuators.position_count[i] = count[i];
  std::array<double, kinematics::JOINT_NUM> joint{};
  std::array<double, kinematics::TASK_NUM> task{};
  kGen2.solver.fk_actuator_to_joint(count, joint, task);
  for (std::size_t k = 0; k < kJointCount; ++k) state.joints.position_rad[k] = joint[k];
  return state;
}

// The state from the IK count of pose q
HandSnapshot state_at(const Active& q)
{
  std::array<int, kActuatorCount> count{};
  kGen2.solver.ik_joint_to_actuator(q, count);
  return state_from_counts(count);
}

// The 16 of the 21 FK angles without the passive q4
Active active_of(const HandSnapshot& state)
{
  Active active{};
  for (std::size_t k = 0; k < 4; ++k) active[k] = state.joints.position_rad[k];
  for (std::size_t f = 0; f < 4; ++f) {
    for (std::size_t k = 0; k < 3; ++k) active[4 + 3 * f + k] = state.joints.position_rad[5 + 4 * f + k];
  }
  return active;
}

// Stiffness 1 (27.4 N m/rad) on thumb j0 only, the rest 0, target filter off for the law alone
Config thumb_j0_gains()
{
  Config config{};
  config.stiffness.fill(0.0);
  config.stiffness[0] = 1.0;
  config.filter_enabled = false;
  return config;
}

// The last frame of 100 cycles on a fixed state, the time the target needs for 50 deg at 250 deg/s
canfd::CommandFrames run_settled(const Active& target, const Config& config, const HandSnapshot& state, double max_effort)
{
  controllers::JointImpedanceController controller(kPeriodNs, kGen2.solver, kGen2.hard_stiffness, kGen2.actuator);
  JointImpedanceTarget command{};
  command.target = target;
  std::array<double, kActuatorCount> limit{};
  limit.fill(max_effort);
  canfd::CommandFrames frames{};
  for (int n = 0; n < 100; ++n) controller.compute(command, config, state, limit, frames);
  return frames;
}

bool all_cst(const canfd::CommandFrames& frames)
{
  for (std::size_t i = 0; i < kActuatorCount; ++i) {
    if (frames.mode_of_operation[i] != canfd::mode_of_operation::kCST) return false;
  }
  return true;
}

// Test 3: compute()
void test_compute()
{
  const HandSnapshot state = state_at(reference_pose());
  const Active pose = active_of(state);

  // a. Thumb j0 1 deg error gives 324.30, truncated to int16
  Active target = pose;
  target[0] += 1.0 * kDeg;
  const auto stiff = run_settled(target, thumb_j0_gains(), state, 30000.0);
  bool others_zero = true;
  for (std::size_t i = 1; i < kActuatorCount; ++i) others_zero = others_zero && stiff.target_effort[i] == 0;
  check(stiff.target_effort[0] >= 323 && stiff.target_effort[0] <= 325 && others_zero && all_cst(stiff),
        "compute: thumb j0 1 deg gives 323..325 on d0 only, CST");

  // b. Error 0, d0 at 6000 rpm, damping ratio 0.62 gives -158.87
  HandSnapshot moving = state;
  moving.actuators.velocity_rpm[0] = 6000;
  const auto damped = run_settled(pose, thumb_j0_gains(), moving, 30000.0);
  check(damped.target_effort[0] >= -160 && damped.target_effort[0] <= -158, "compute: damping from the drive rpm");

  // c. A 10 deg error is cut at max_effort
  Active far = pose;
  far[0] += 10.0 * kDeg;
  check(run_settled(far, thumb_j0_gains(), state, 1000.0).target_effort[0] == 1000, "compute: clamped to max_effort");

  // d. A NaN joint gives effort 0
  HandSnapshot unknown = state;
  unknown.joints.position_rad.fill(std::nan(""));
  const auto blind = run_settled(target, thumb_j0_gains(), unknown, 1000.0);
  bool zero = all_cst(blind);
  for (std::size_t i = 0; i < kActuatorCount; ++i) zero = zero && blind.target_effort[i] == 0;
  check(zero, "compute: a NaN pose sends zero effort");

  // e. Home pose (count 0, joint 0) and thumb j0 1 deg give a finite effort within max_effort
  HandSnapshot home{};
  Active home_target{};
  home_target[0] = 1.0 * kDeg;
  const auto edge = run_settled(home_target, thumb_j0_gains(), home, 1000.0);
  bool bounded = all_cst(edge);
  for (std::size_t i = 0; i < kActuatorCount; ++i) bounded = bounded && std::abs(edge.target_effort[i]) <= 1000;
  check(bounded && edge.target_effort[0] > 0, "compute: the home pose gives a bounded effort toward the target");

  // f. The target filter (10 Hz default) starts at the measured pose, about 0 on the first cycle
  //    and the 1 deg effort after 1 s
  {
    Config filtered = thumb_j0_gains();
    filtered.filter_enabled = true;
    controllers::JointImpedanceController controller(kPeriodNs, kGen2.solver, kGen2.hard_stiffness, kGen2.actuator);
    JointImpedanceTarget command{};
    command.target = target;
    std::array<double, kActuatorCount> limit{};
    limit.fill(30000.0);
    canfd::CommandFrames frames{};
    controller.compute(command, filtered, state, limit, frames);
    const int first = frames.target_effort[0];
    for (int k = 1; k < 500; ++k) controller.compute(command, filtered, state, limit, frames);
    check(std::abs(first) <= 1 && frames.target_effort[0] >= 323 && frames.target_effort[0] <= 325,
          "compute: the target filter starts at the measured pose and settles on the target");
  }

  // g. The target moves at most 250 deg/s: a 1 deg step is 0.5 deg (162.15) on the first cycle
  //    and 1 deg (324.30) on the second
  {
    controllers::JointImpedanceController controller(kPeriodNs, kGen2.solver, kGen2.hard_stiffness, kGen2.actuator);
    JointImpedanceTarget command{};
    command.target = target;
    std::array<double, kActuatorCount> limit{};
    limit.fill(30000.0);
    canfd::CommandFrames frames{};
    controller.compute(command, thumb_j0_gains(), state, limit, frames);
    const int half = frames.target_effort[0];
    controller.compute(command, thumb_j0_gains(), state, limit, frames);
    check(half >= 161 && half <= 163 && frames.target_effort[0] >= 323 && frames.target_effort[0] <= 325,
          "compute: the target moves at most 250 deg/s");
  }

  // h. A new stiffness is approached with a 0.2 s time constant: changed from 1 to 0.5, the next
  //    cycle is at 0.995, 322.7
  {
    Config ramp = thumb_j0_gains();
    controllers::JointImpedanceController controller(kPeriodNs, kGen2.solver, kGen2.hard_stiffness, kGen2.actuator);
    JointImpedanceTarget command{};
    command.target = target;
    std::array<double, kActuatorCount> limit{};
    limit.fill(30000.0);
    canfd::CommandFrames frames{};
    controller.compute(command, ramp, state, limit, frames);
    ramp.stiffness[0] = 0.5;
    controller.compute(command, ramp, state, limit, frames);
    check(frames.target_effort[0] >= 321 && frames.target_effort[0] <= 324, "compute: a new stiffness is approached, not jumped to");
  }

  // Thumb j0 at 2 deg (d0 4197), i and j change d0 only
  std::array<int, kActuatorCount> near_stop{};
  kGen2.solver.ik_joint_to_actuator(pose_deg({2, 20, 0, 20}, {0, 20, 20}), near_stop);

  // i. A -1 deg target is raised to d0 1000 (0.486 deg)
  {
    const HandSnapshot at_2deg = state_from_counts(near_stop);
    Active below = active_of(at_2deg);
    below[0] = -1.0 * kDeg;
    std::array<int, kActuatorCount> margin_count = near_stop;
    margin_count[0] = 1000;
    Active margin = below;
    margin[0] = active_of(state_from_counts(margin_count))[0];
    const int raised = run_settled(below, thumb_j0_gains(), at_2deg, 30000.0).target_effort[0];
    const int direct = run_settled(margin, thumb_j0_gains(), at_2deg, 30000.0).target_effort[0];
    check(std::abs(raised - direct) <= 1, "compute: a target below count 1000 is raised to it");
  }

  // j. Below count 1000 only the negative bound tapers to 0 at count 0, d0 500 at 30000 rpm
  //    gives -500
  {
    auto at = [&](int d0, double rpm) {
      std::array<int, kActuatorCount> count = near_stop;
      count[0] = d0;
      HandSnapshot s = state_from_counts(count);
      s.actuators.velocity_rpm[0] = rpm;
      return s;
    };
    const HandSnapshot zone = at(500, 30000);
    check(run_settled(active_of(zone), thumb_j0_gains(), zone, 1000.0).target_effort[0] == -500,
          "compute: the effort toward the stop tapers below count 1000");
    const HandSnapshot resting = at(500, 0);
    Active out = active_of(resting);
    out[0] += 10.0 * kDeg;
    check(run_settled(out, thumb_j0_gains(), resting, 1000.0).target_effort[0] == 1000,
          "compute: the effort away from the stop keeps max_effort");
    const HandSnapshot beyond = at(-200, 30000);
    check(run_settled(active_of(beyond), thumb_j0_gains(), beyond, 1000.0).target_effort[0] == 0,
          "compute: past the stop nothing pushes toward it");
  }
}

}  // namespace

int main()
{
  test_joint_torque_to_effort(kGen2, 1.0);
  test_joint_torque_to_effort(kGen2B, 2.0);
  test_joint_impedance_torque();
  test_compute();

  std::printf("joint_impedance_controller test: %s\n", g_failures == 0 ? "OK" : "FAIL");
  return g_failures == 0 ? 0 : 1;
}
