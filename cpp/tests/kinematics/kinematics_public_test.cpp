// hand_kinematics.hpp on Gen2: assembled FK, task FK and task IK, black box
// FK is the reference for IK, checked by round trips

#include <array>
#include <cmath>
#include <cstdio>
#include <vector>

#include <aidin_hand2/hand/hand_kinematics.hpp>
#include <aidin_hand2/types/description.hpp>

#include "hand_core/model/model_composition.hpp"
#include "types/capacity.hpp"

using namespace aidin_hand2;

namespace
{

int g_failures = 0;

void check(bool ok, const char* what)
{
  if (!ok) { std::printf("  FAIL: %s\n", what); ++g_failures; }
}

constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;
constexpr HandModel kModel = HandModel::Gen2;

// Round trip bounds, the task one catching only a round trip that does not close
constexpr double kJointTolRad = 1e-3;
constexpr double kTaskTolMm = 25.0;

// Active joint index (16) to joint index (21), skipping each finger's passive q4
int active_to_joint(int a)
{
  if (a < 4) return a;
  const int f = (a - 4) / 3;
  const int l = (a - 4) % 3;
  return 5 + 4 * f + l;
}
// Joint indices of the five passive q4
constexpr std::array<int, 5> kPassiveJointSlots{{4, 8, 12, 16, 20}};

double max_abs_diff(const double* a, const double* b, int n)
{
  double w = 0.0;
  for (int i = 0; i < n; ++i) w = std::fmax(w, std::fabs(a[i] - b[i]));
  return w;
}

// Poses inside the workspace, in deg
// Thumb q0, q1 flex, q2 abd, q3, then per long finger q1 abd, q2 flex, q3
using Pose = std::array<double, kActiveJointCount>;
constexpr std::array<Pose, 4> kPosesDeg{{
    { 0,  0,  0,  0,    0, 10, 10,   0, 10, 10,   0, 10, 10,   0, 10, 10},
    {15, 25,  5, 25,    5, 30, 30,  -5, 25, 35,   5, 20, 25,  -3, 15, 20},
    {30, 40,  8, 35,    8, 50, 45,  -8, 40, 50,   6, 35, 40,  -4, 25, 30},
    {10, 35, -6, 20,   -6, 45, 55,   7, 30, 25,  -4, 15, 45,   5, 40, 15},
}};

std::vector<double> pose_to_rad(const Pose& deg)
{
  std::vector<double> r(deg.size());
  for (std::size_t i = 0; i < deg.size(); ++i) r[i] = deg[i] * kDeg2Rad;
  return r;
}

// The public calls on kModel, each returning what it wrote into out
std::vector<int> ik_joint(const std::vector<double>& active_joint)
{
  std::vector<int> encoder;
  ik_joint_to_actuator(kModel, active_joint, encoder);
  return encoder;
}

std::vector<double> fk_joint(const std::vector<int>& encoder)
{
  std::vector<double> joint;
  fk_actuator_to_joint(kModel, encoder, joint);
  return joint;
}

std::vector<double> fk_task(const std::vector<int>& encoder)
{
  std::vector<double> task;
  fk_actuator_to_task(kModel, encoder, task);
  return task;
}

std::vector<double> ik_task(const std::vector<double>& task)
{
  std::vector<double> active_joint;
  ik_task_to_joint(kModel, task, active_joint);
  return active_joint;
}

std::vector<double> ik_oriented(const std::vector<double>& oriented_task)
{
  std::vector<double> active_joint;
  ik_oriented_task_to_joint(kModel, oriented_task, active_joint);
  return active_joint;
}

void test_fk_actuator_to_joint()
{
  double worst_recover = 0.0;
  for (const Pose& deg : kPosesDeg) {
    const std::vector<double> active = pose_to_rad(deg);
    const std::vector<int> encoder = ik_joint(active);
    const std::vector<double> joint = fk_joint(encoder);

    bool all_finite = true;
    for (double v : joint) all_finite = all_finite && std::isfinite(v);
    check(all_finite, "fk_actuator_to_joint: non-finite joint");

    // IK clamps the encoder at 0
    bool enc_nonneg = true;
    for (int e : encoder) enc_nonneg = enc_nonneg && (e >= 0);
    check(enc_nonneg, "ik_joint_to_actuator: negative encoder");

    // The active slots of the FK output recover the input
    for (int a = 0; a < static_cast<int>(kActiveJointCount); ++a) {
      const double err = std::fabs(joint[active_to_joint(a)] - active[a]);
      worst_recover = std::fmax(worst_recover, err);
    }

    // The five passive q4 are finite and in a loose physical range
    for (int slot : kPassiveJointSlots) {
      const double v = joint[slot];
      check(std::isfinite(v), "passive q4 non-finite");
      check(v > -60.0 * kDeg2Rad && v < 120.0 * kDeg2Rad, "passive q4 out of the physical range");
    }
  }
  std::printf("  fk_actuator_to_joint: worst active recovery %.3e rad (%.5f deg)\n",
              worst_recover, worst_recover / kDeg2Rad);
  check(worst_recover < kJointTolRad, "fk_actuator_to_joint: active joint round trip fails");
}

void test_fk_actuator_to_task()
{
  const std::vector<int> enc_a =
      ik_joint(pose_to_rad(kPosesDeg[1]));
  const std::vector<int> enc_b =
      ik_joint(pose_to_rad(kPosesDeg[2]));

  const std::vector<double> task_a  = fk_task(enc_a);
  const std::vector<double> task_a2 = fk_task(enc_a);
  const std::vector<double> task_b  = fk_task(enc_b);

  bool all_finite = true;
  for (double v : task_a) all_finite = all_finite && std::isfinite(v);
  check(all_finite, "fk_actuator_to_task: non-finite coordinate");

  check(max_abs_diff(task_a.data(), task_a2.data(), task_a.size()) == 0.0,
        "fk_actuator_to_task: non-deterministic");

  check(max_abs_diff(task_a.data(), task_b.data(), task_a.size()) > 1.0,
        "fk_actuator_to_task: does not respond to the input");

  // Each fingertip is away from the origin
  for (int d = 0; d < static_cast<int>(kFingerCount); ++d) {
    const double* p = &task_a[3 * d];
    check(std::hypot(std::hypot(p[0], p[1]), p[2]) > 1.0, "a fingertip at the origin");
  }
}

void test_ik_task_and_oriented()
{
  double worst_task_rt = 0.0;
  double worst_oriented_rt = 0.0;

  for (const Pose& deg : kPosesDeg) {
    const std::vector<int> enc = ik_joint(pose_to_rad(deg));
    const std::vector<double> task = fk_task(enc);

    const std::vector<double> j_xyz  = ik_task(task);
    const std::vector<double> j_xyz2 = ik_task(task);
    bool finite_xyz = true;
    for (double v : j_xyz) finite_xyz = finite_xyz && std::isfinite(v);
    check(finite_xyz, "ik_task_to_joint: non-finite solution");
    check(max_abs_diff(j_xyz.data(), j_xyz2.data(), kActiveJointCount) == 0.0,
          "ik_task_to_joint: non-deterministic");

    // Task round trip through the actuators
    const std::vector<double> task_back = fk_task(ik_joint(j_xyz));
    worst_task_rt = std::fmax(worst_task_rt, max_abs_diff(task.data(), task_back.data(), task.size()));

    // Oriented task: thumb xyz and direction, then xyz of each long finger
    std::vector<double> ot(composition_of(kModel).oriented_task_length);
    ot[0] = task[0]; ot[1] = task[1]; ot[2] = task[2];
    ot[3] = 0.2; ot[4] = -0.3; ot[5] = 0.9;              // thumb direction, normalized inside
    for (int f = 0; f < 4; ++f) {
      ot[6 + 3 * f] = task[3 + 3 * f];
      ot[7 + 3 * f] = task[4 + 3 * f];
      ot[8 + 3 * f] = task[5 + 3 * f];
    }

    const std::vector<double> j_or  = ik_oriented(ot);
    const std::vector<double> j_or2 = ik_oriented(ot);
    bool finite_or = true;
    for (double v : j_or) finite_or = finite_or && std::isfinite(v);
    check(finite_or, "ik_oriented_task_to_joint: non-finite solution");
    check(max_abs_diff(j_or.data(), j_or2.data(), kActiveJointCount) == 0.0,
          "ik_oriented_task_to_joint: non-deterministic");

    // A scaled direction gives the same solution
    std::vector<double> ot_scaled = ot;
    ot_scaled[3] *= 2.0; ot_scaled[4] *= 2.0; ot_scaled[5] *= 2.0;
    const std::vector<double> j_or_scaled =
        ik_oriented(ot_scaled);
    check(max_abs_diff(j_or.data(), j_or_scaled.data(), kActiveJointCount) < 1e-9,
          "oriented IK: the solution changes with the direction scale");

    // Oriented and xyz IK give the same long finger solution
    check(max_abs_diff(&j_or[4], &j_xyz[4], kActiveJointCount - 4) < 1e-9,
          "oriented and xyz long finger solutions differ");

    // A different direction changes the thumb solution
    std::vector<double> ot_dir = ot;
    ot_dir[3] = 0.9; ot_dir[4] = 0.1; ot_dir[5] = 0.2;
    const std::vector<double> j_or_dir = ik_oriented(ot_dir);
    check(max_abs_diff(j_or.data(), j_or_dir.data(), 4) > 1e-3,
          "oriented IK: the thumb solution ignores the direction");

    // Long finger round trip of the oriented IK
    const std::vector<double> or_back = fk_task(ik_joint(j_or));
    worst_oriented_rt = std::fmax(worst_oriented_rt, max_abs_diff(&task[3], &or_back[3], task.size() - 3));
  }

  std::printf("  ik_task_to_joint:          worst task round trip %.4f mm\n", worst_task_rt);
  std::printf("  ik_oriented_task_to_joint: worst finger round trip %.4f mm\n", worst_oriented_rt);
  check(worst_task_rt < kTaskTolMm, "ik_task_to_joint: task round trip fails");
  check(worst_oriented_rt < kTaskTolMm, "ik_oriented_task_to_joint: finger round trip fails");
}

}  // namespace

int main()
{
  std::printf("[fk_actuator_to_joint]\n");
  test_fk_actuator_to_joint();
  std::printf("[fk_actuator_to_task]\n");
  test_fk_actuator_to_task();
  std::printf("[ik_task/oriented_task_to_joint]\n");
  test_ik_task_and_oriented();

  std::printf("kinematics_public_test: %s\n", g_failures == 0 ? "PASS" : "FAIL");
  return g_failures;
}
