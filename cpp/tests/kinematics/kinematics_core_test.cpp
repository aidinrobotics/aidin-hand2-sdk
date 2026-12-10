// Each kinematics archive without the SDK: round trips with FK as the IK reference
// build-kinematics.sh defines AIDIN_HAND2_KIN_ONLY_A or _B to test one model

#include <array>
#include <cmath>
#include <cstdio>

#include "hand_core/kinematics/kinematics.hpp"
#if !defined(AIDIN_HAND2_KIN_ONLY_B)
#include "hand_core/kinematics/gen2/kinematics.hpp"
#endif
#if !defined(AIDIN_HAND2_KIN_ONLY_A)
#include "hand_core/kinematics/gen2b/kinematics.hpp"
#endif

using namespace aidin_hand2::kinematics;

namespace
{

int g_failures = 0;

void check(bool ok, const char* what)
{
  if (!ok) { std::printf("  FAIL: %s\n", what); ++g_failures; }
}

constexpr double kDeg2Rad  = 3.14159265358979323846 / 180.0;
constexpr double kJointTolDeg = 0.05;
constexpr double kTaskTolMm   = 2.0;

// Active joint index (16) to joint index (21), skipping each digit's passive q4
int active_to_joint_index(int active)
{
  if (active < THUMB_ACTIVE_JOINT_COUNT) { return active; }
  const int f = (active - THUMB_ACTIVE_JOINT_COUNT) / LONG_FINGER_ACTIVE_JOINT_COUNT;
  const int k = (active - THUMB_ACTIVE_JOINT_COUNT) % LONG_FINGER_ACTIVE_JOINT_COUNT;
  return THUMB_JOINT_COUNT + f * LONG_FINGER_JOINT_COUNT + k;
}

// Flexion on thumb q0, q1, q3 and long finger q2, q3
// Abduction on thumb q2 and long finger q1
std::array<double, ACTIVE_JOINT_NUM> pose(double flex_deg, double abd_deg)
{
  const double f = flex_deg * kDeg2Rad;
  const double a = abd_deg * kDeg2Rad;
  std::array<double, ACTIVE_JOINT_NUM> aj{};
  aj[0] = f; aj[1] = f; aj[2] = a; aj[3] = f;
  for (int k = 0; k < LONG_FINGER_COUNT; ++k) {
    const int base = THUMB_ACTIVE_JOINT_COUNT + k * LONG_FINGER_ACTIVE_JOINT_COUNT;
    aj[base + 0] = a; aj[base + 1] = f; aj[base + 2] = f;
  }
  return aj;
}

bool all_finite(const double* v, int n)
{
  for (int i = 0; i < n; ++i) { if (!std::isfinite(v[i])) { return false; } }
  return true;
}

struct Pose { double flex_deg; double abd_deg; };
constexpr Pose kPoses[] = {{10, 0}, {25, 0}, {40, 0}, {25, 5}, {35, 8}};

void test_joint_round_trip(const Solver& solver)
{
  double worst_deg = 0.0;
  for (const Pose& p : kPoses) {
    const auto aj = pose(p.flex_deg, p.abd_deg);

    std::array<int, ACTUATOR_NUM> encoder{};
    solver.ik_joint_to_actuator(aj, encoder);
    for (int i = 0; i < ACTUATOR_NUM; ++i) {
      check(encoder[i] >= 0, "negative encoder, the clamp at 0 is broken");
    }

    std::array<double, JOINT_NUM> joint{};
    std::array<double, TASK_NUM> task{};
    solver.fk_actuator_to_joint(encoder, joint, task);
    check(all_finite(joint.data(), JOINT_NUM), "non-finite FK joint");
    check(all_finite(task.data(), TASK_NUM), "non-finite FK task");

    for (int i = 0; i < ACTIVE_JOINT_NUM; ++i) {
      const double d = std::fabs(joint[active_to_joint_index(i)] - aj[i]) / kDeg2Rad;
      if (d > worst_deg) { worst_deg = d; }
    }
  }
  std::printf("  joint round trip worst %.4f deg (bound %.2f)\n", worst_deg, kJointTolDeg);
  check(worst_deg < kJointTolDeg, "active joint round trip fails");
}

// Only the task is compared, the thumb joints may come back as another solution
void test_task_round_trip(const Solver& solver)
{
  double worst_mm = 0.0;
  for (const Pose& p : kPoses) {
    const auto aj = pose(p.flex_deg, p.abd_deg);

    std::array<int, ACTUATOR_NUM> encoder{};
    solver.ik_joint_to_actuator(aj, encoder);
    std::array<double, JOINT_NUM> joint{};
    std::array<double, TASK_NUM> task{};
    solver.fk_actuator_to_joint(encoder, joint, task);

    std::array<double, ACTIVE_JOINT_NUM> solved{};
    solver.ik_task_to_joint(task, solved);
    check(all_finite(solved.data(), ACTIVE_JOINT_NUM), "non-finite IK solution");

    std::array<int, ACTUATOR_NUM> encoder2{};
    solver.ik_joint_to_actuator(solved, encoder2);
    std::array<double, JOINT_NUM> joint2{};
    std::array<double, TASK_NUM> task2{};
    solver.fk_actuator_to_joint(encoder2, joint2, task2);

    for (int i = 0; i < TASK_NUM; ++i) {
      const double d = std::fabs(task[i] - task2[i]);
      if (d > worst_mm) { worst_mm = d; }
    }
  }
  std::printf("  task round trip worst %.4f mm (bound %.2f)\n", worst_mm, kTaskTolMm);
  check(worst_mm < kTaskTolMm, "fingertip task round trip fails");
}

void test_determinism(const Solver& solver)
{
  const auto aj = pose(25, 0);
  std::array<int, ACTUATOR_NUM> encoder{};
  solver.ik_joint_to_actuator(aj, encoder);
  std::array<double, JOINT_NUM> joint{};
  std::array<double, TASK_NUM> task{};
  solver.fk_actuator_to_joint(encoder, joint, task);

  std::array<double, ACTIVE_JOINT_NUM> first{};
  std::array<double, ACTIVE_JOINT_NUM> second{};
  solver.ik_task_to_joint(task, first);
  solver.ik_task_to_joint(task, second);
  check(first == second, "ik_task_to_joint gives another solution for the same input");

  // Oriented form: the thumb takes xyz and a unit direction, the long fingers xyz
  std::array<double, ORIENTED_TASK_NUM> oriented{};
  for (int i = 0; i < THUMB_TASK_COUNT; ++i) { oriented[i] = task[i]; }
  oriented[3] = 0.0; oriented[4] = 0.0; oriented[5] = 1.0;
  for (int i = THUMB_ORIENTED_TASK_COUNT; i < ORIENTED_TASK_NUM; ++i) {
    oriented[i] = task[i - (THUMB_ORIENTED_TASK_COUNT - THUMB_TASK_COUNT)];
  }
  std::array<double, ACTIVE_JOINT_NUM> oriented_solved{};
  solver.ik_oriented_task_to_joint(oriented, oriented_solved);
  check(all_finite(oriented_solved.data(), ACTIVE_JOINT_NUM),
        "non-finite ik_oriented_task_to_joint solution");
}

void run(const char* label, const Solver& solver)
{
  std::printf("== %s ==\n", label);
  std::printf("[joint round trip]\n");
  test_joint_round_trip(solver);
  std::printf("[task round trip]\n");
  test_task_round_trip(solver);
  std::printf("[determinism, finiteness]\n");
  test_determinism(solver);
}

}  // namespace

int main()
{
#if !defined(AIDIN_HAND2_KIN_ONLY_B)
  run("gen2", gen2::kSolver);
#endif
#if !defined(AIDIN_HAND2_KIN_ONLY_A)
  run("gen2b", gen2b::kSolver);
#endif

  std::printf("kinematics_core_test: %s\n", g_failures == 0 ? "PASS" : "FAIL");
  return g_failures;
}
