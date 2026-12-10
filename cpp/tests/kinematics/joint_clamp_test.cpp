// JointPositionCommand::clamp in both WorkspaceClamp modes, against the boundary probed from clamp itself

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include <aidin_hand2/hand/hand_kinematics.hpp>
#include <aidin_hand2/types/command.hpp>
#include <aidin_hand2/types/config.hpp>

#include "types/capacity.hpp"

using namespace aidin_hand2;

namespace
{

int g_failures = 0;

// Commands sized for Gen2, whose clamp table these checks read
const HandDescription& gen2() { return get_description(HandModel::Gen2); }

void check(bool ok, const std::string& what)
{
  if (!ok) { std::printf("  FAIL: %s\n", what.c_str()); ++g_failures; }
}

constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;

// Same values as joint_clamp.cpp, shared by Gen2 and Gen2B
constexpr double kThumbFlexionMaxDeg = 59.00, kLongFlexionMaxDeg = 96.20;
constexpr double kThumbJ0MaxDeg = 108.8, kThumbJ3MaxDeg = 75.0, kLongDistalMaxDeg = 80.0;

struct FingerUnderTest
{
  const char* name;
  int abduction_slot, flexion_slot;
  double flexion_max_deg;
};
constexpr std::array<FingerUnderTest, 2> kFingers{{
    {"thumb", 2, 1, kThumbFlexionMaxDeg},
    {"long",  4, 5, kLongFlexionMaxDeg},   // index, same boundary as middle, ring and baby
}};

constexpr std::array<WorkspaceClamp, 2> kModes{{WorkspaceClamp::PreserveFlexion, WorkspaceClamp::Nearest}};

std::string named(const char* what, WorkspaceClamp mode) { return std::string(to_string(mode)) + ": " + what; }

void clamp_target(const FingerUnderTest& finger, WorkspaceClamp mode, double flexion_deg, double abduction_deg,
                  double& out_flexion_deg, double& out_abduction_deg)
{
  JointPositionCommand command(gen2());
  command.target[finger.flexion_slot]   = flexion_deg * kDeg2Rad;
  command.target[finger.abduction_slot] = abduction_deg * kDeg2Rad;
  command.clamp(gen2(), mode);
  out_flexion_deg   = command.target[finger.flexion_slot] / kDeg2Rad;
  out_abduction_deg = command.target[finger.abduction_slot] / kDeg2Rad;
}

// Inside is the same in both modes, probed with Nearest
bool passes_through(const FingerUnderTest& finger, double flexion_deg, double abduction_deg)
{
  double clamped_flexion_deg = 0.0, clamped_abduction_deg = 0.0;
  clamp_target(finger, WorkspaceClamp::Nearest, flexion_deg, abduction_deg, clamped_flexion_deg,
               clamped_abduction_deg);
  return std::fabs(clamped_flexion_deg - flexion_deg) < 1e-9 &&
         std::fabs(clamped_abduction_deg - abduction_deg) < 1e-9;
}

// Largest abduction clamp leaves alone at this flexion, -1 = not even 0 passes
double probe_boundary(const FingerUnderTest& finger, double flexion_deg)
{
  if (!passes_through(finger, flexion_deg, 0.0)) return -1.0;
  double inside_abduction_deg = 0.0, outside_abduction_deg = 60.0;
  for (int iteration = 0; iteration < 60; ++iteration) {
    const double middle_abduction_deg = 0.5 * (inside_abduction_deg + outside_abduction_deg);
    if (passes_through(finger, flexion_deg, middle_abduction_deg))
      inside_abduction_deg = middle_abduction_deg;
    else
      outside_abduction_deg = middle_abduction_deg;
  }
  return inside_abduction_deg;
}

void test_joins_are_continuous(const FingerUnderTest& finger)
{
  constexpr double kStepDeg = 0.01;
  // A change per step past this that survives a kRefine times finer rescan is a break
  constexpr double kAllowedJumpDeg = 0.50;
  constexpr int kRefine = 100;
  double previous_boundary_deg = probe_boundary(finger, 0.0);
  double worst_jump_deg = 0.0, worst_jump_flexion_deg = 0.0;
  int unexpected_jumps = 0;
  for (double flexion_deg = kStepDeg; flexion_deg <= finger.flexion_max_deg; flexion_deg += kStepDeg) {
    const double boundary_deg = probe_boundary(finger, flexion_deg);
    if (boundary_deg < 0.0 || previous_boundary_deg < 0.0) { previous_boundary_deg = boundary_deg; continue; }
    double jump_deg = std::fabs(boundary_deg - previous_boundary_deg);
    if (jump_deg > kAllowedJumpDeg) {
      double fine_previous_deg = previous_boundary_deg;
      jump_deg = 0.0;
      for (int step = 1; step <= kRefine; ++step) {
        const double fine_deg = probe_boundary(finger, flexion_deg - kStepDeg + step * kStepDeg / kRefine);
        if (fine_deg >= 0.0 && fine_previous_deg >= 0.0 && fine_deg > 1e-6)
          jump_deg = std::fmax(jump_deg, std::fabs(fine_deg - fine_previous_deg));
        fine_previous_deg = fine_deg;
      }
    }
    if (jump_deg > kAllowedJumpDeg) {
      // Only a drop onto the zero-abduction floor is allowed
      if (boundary_deg > 1e-6) {
        ++unexpected_jumps;
        if (jump_deg > worst_jump_deg) { worst_jump_deg = jump_deg; worst_jump_flexion_deg = flexion_deg; }
      }
    }
    previous_boundary_deg = boundary_deg;
  }
  if (unexpected_jumps != 0)
    std::printf("  %s: %d boundary breaks, worst %.3f deg at flexion %.2f deg\n",
                finger.name, unexpected_jumps, worst_jump_deg, worst_jump_flexion_deg);
  check(unexpected_jumps == 0, "the boundary breaks at a piece seam");
}

void test_inside_passes_and_outside_lands_inside(const FingerUnderTest& finger, WorkspaceClamp mode)
{
  int moved_inside_target = 0, landed_outside = 0;
  for (double flexion_deg = -5.0; flexion_deg <= finger.flexion_max_deg + 8.0; flexion_deg += 0.5) {
    const double boundary_deg = probe_boundary(finger, flexion_deg);
    for (double abduction_deg = -45.0; abduction_deg <= 45.0; abduction_deg += 0.5) {
      double clamped_flexion_deg = 0.0, clamped_abduction_deg = 0.0;
      clamp_target(finger, mode, flexion_deg, abduction_deg, clamped_flexion_deg, clamped_abduction_deg);
      // An inside target is left alone
      if (boundary_deg >= 0.0 && flexion_deg >= 0.0 && std::fabs(abduction_deg) <= boundary_deg - 1e-6) {
        if (std::fabs(clamped_flexion_deg - flexion_deg) > 1e-9 ||
            std::fabs(clamped_abduction_deg - abduction_deg) > 1e-9) ++moved_inside_target;
      }
      // The result is always inside the boundary
      const double clamped_boundary_deg = probe_boundary(finger, clamped_flexion_deg);
      if (clamped_boundary_deg < 0.0 ||
          std::fabs(clamped_abduction_deg) > clamped_boundary_deg + 1e-6) ++landed_outside;
    }
  }
  if (moved_inside_target) std::printf("  %s: %d inside moved\n", finger.name, moved_inside_target);
  if (landed_outside) std::printf("  %s: %d landed outside\n", finger.name, landed_outside);
  check(moved_inside_target == 0, named("clamp moved a target inside the workspace", mode));
  check(landed_outside == 0, named("a clamp result is outside the boundary", mode));
}

// PreserveFlexion keeps the flexion in range and lowers the abduction straight down to the boundary
void test_preserve_flexion_sweep(const FingerUnderTest& finger)
{
  int flexion_moved = 0, abduction_off = 0;
  for (double flexion_deg = -5.0; flexion_deg <= finger.flexion_max_deg + 8.0; flexion_deg += 0.5) {
    const double kept_flexion_deg = std::clamp(flexion_deg, 0.0, finger.flexion_max_deg);
    const double boundary_deg = probe_boundary(finger, kept_flexion_deg);
    for (double abduction_deg = -45.0; abduction_deg <= 45.0; abduction_deg += 0.5) {
      double clamped_flexion_deg = 0.0, clamped_abduction_deg = 0.0;
      clamp_target(finger, WorkspaceClamp::PreserveFlexion, flexion_deg, abduction_deg, clamped_flexion_deg,
                   clamped_abduction_deg);
      if (std::fabs(clamped_flexion_deg - kept_flexion_deg) > 1e-9) ++flexion_moved;
      const double expected_abduction_deg = std::copysign(std::fmin(std::fabs(abduction_deg), boundary_deg),
                                                          abduction_deg);
      if (std::fabs(clamped_abduction_deg - expected_abduction_deg) > 1e-6) ++abduction_off;
    }
  }
  if (flexion_moved) std::printf("  %s: %d flexion moved\n", finger.name, flexion_moved);
  if (abduction_off) std::printf("  %s: %d abduction off the boundary\n", finger.name, abduction_off);
  check(flexion_moved == 0, "preserve_flexion moved the flexion");
  check(abduction_off == 0, "preserve_flexion did not lower the abduction to the boundary");
}

// clamp lands no farther from the target than the nearest probed boundary sample
void test_projection_is_shortest(const FingerUnderTest& finger)
{
  std::vector<std::array<double, 2>> boundary_samples;
  for (double flexion_deg = 0.0; flexion_deg <= finger.flexion_max_deg; flexion_deg += 0.02) {
    const double boundary_deg = probe_boundary(finger, flexion_deg);
    if (boundary_deg >= 0.0) boundary_samples.push_back({flexion_deg, boundary_deg});
  }
  check(boundary_samples.size() > 100, "too few boundary samples");

  double worst_excess_deg = 0.0;
  int checked = 0;
  for (double flexion_deg = -4.0; flexion_deg <= finger.flexion_max_deg + 6.0; flexion_deg += 1.3)
    for (double abduction_deg = 0.5; abduction_deg <= 44.0; abduction_deg += 1.7) {
      double clamped_flexion_deg = 0.0, clamped_abduction_deg = 0.0;
      clamp_target(finger, WorkspaceClamp::Nearest, flexion_deg, abduction_deg, clamped_flexion_deg,
                   clamped_abduction_deg);
      const double query_flexion_deg = std::fmax(0.0, flexion_deg);
      if (std::fabs(clamped_flexion_deg - query_flexion_deg) < 1e-9 &&
          std::fabs(clamped_abduction_deg - abduction_deg) < 1e-9) continue;   // inside, left alone
      const double clamped_distance_deg =
          std::hypot(query_flexion_deg - clamped_flexion_deg, abduction_deg - clamped_abduction_deg);
      double sampled_distance_deg = 1e300;
      for (const std::array<double, 2>& sample : boundary_samples)
        sampled_distance_deg = std::fmin(sampled_distance_deg,
            std::hypot(query_flexion_deg - sample[0], abduction_deg - sample[1]));
      worst_excess_deg = std::fmax(worst_excess_deg, clamped_distance_deg - sampled_distance_deg);
      ++checked;
    }
  std::printf("  %s: %d projections checked, worst excess over the samples %+.4f deg\n",
              finger.name, checked, worst_excess_deg);
  // The bound is the sample spacing
  check(worst_excess_deg < 0.02, "the clamp projection is not the shortest");
}

void test_symmetry_and_known_points(WorkspaceClamp mode)
{
  for (const FingerUnderTest& finger : kFingers) {
    // Flipping the abduction sign of the target flips it in the result only
    int asymmetric = 0;
    for (double flexion_deg = 0.0; flexion_deg <= finger.flexion_max_deg; flexion_deg += 0.7)
      for (double abduction_deg = 1.0; abduction_deg <= 44.0; abduction_deg += 1.1) {
        double positive_flexion_deg = 0.0, positive_abduction_deg = 0.0;
        double negative_flexion_deg = 0.0, negative_abduction_deg = 0.0;
        clamp_target(finger, mode, flexion_deg,  abduction_deg, positive_flexion_deg, positive_abduction_deg);
        clamp_target(finger, mode, flexion_deg, -abduction_deg, negative_flexion_deg, negative_abduction_deg);
        if (std::fabs(positive_flexion_deg - negative_flexion_deg) > 1e-12 ||
            std::fabs(positive_abduction_deg + negative_abduction_deg) > 1e-12) ++asymmetric;
      }
    check(asymmetric == 0, named("abduction sign symmetry is broken", mode));

    // Negative flexion goes to 0, flexion past the limit to the limit
    double clamped_flexion_deg = 0.0, clamped_abduction_deg = 0.0;
    clamp_target(finger, mode, -30.0, 0.0, clamped_flexion_deg, clamped_abduction_deg);
    check(std::fabs(clamped_flexion_deg) < 1e-9, named("negative flexion is not clamped to 0", mode));
    clamp_target(finger, mode, finger.flexion_max_deg + 20.0, 0.0, clamped_flexion_deg, clamped_abduction_deg);
    check(clamped_flexion_deg <= finger.flexion_max_deg + 1e-9, named("flexion exceeds the limit", mode));
    check(std::fabs(clamped_flexion_deg - finger.flexion_max_deg) < 1e-9,
          named("flexion past the limit does not land on the limit", mode));
  }

  // On a flat stretch clamp keeps the flexion and lowers abduction to the boundary
  for (const FingerUnderTest& finger : kFingers) {
    // Flat = the same boundary 0.5 deg either side, a finger with none is skipped
    double plateau_flexion_deg = -1.0, plateau_boundary_deg = -1.0;
    for (double flexion_deg = 1.0; flexion_deg <= finger.flexion_max_deg - 1.0; flexion_deg += 0.5) {
      const double here  = probe_boundary(finger, flexion_deg);
      const double left  = probe_boundary(finger, flexion_deg - 0.5);
      const double right = probe_boundary(finger, flexion_deg + 0.5);
      if (here <= 0.0 || left <= 0.0 || right <= 0.0) continue;
      if (std::fabs(here - left) < 1e-6 && std::fabs(here - right) < 1e-6) {
        plateau_flexion_deg  = flexion_deg;
        plateau_boundary_deg = here;
        break;
      }
    }
    if (plateau_flexion_deg < 0.0) {
      std::printf("  %s: no flat stretch, plateau check skipped\n", finger.name);
      continue;
    }
    double clamped_flexion_deg = 0.0, clamped_abduction_deg = 0.0;
    clamp_target(finger, mode, plateau_flexion_deg, 44.0, clamped_flexion_deg, clamped_abduction_deg);
    check(std::fabs(clamped_flexion_deg - plateau_flexion_deg) < 1e-6,
          named("flexion moved for a target outside a plateau", mode));
    check(std::fabs(clamped_abduction_deg - plateau_boundary_deg) < 1e-6,
          named("abduction is not lowered to the boundary on a plateau", mode));
  }
}

// PreserveFlexion at points worked out by hand from the piece tables
void test_preserve_flexion_known_points()
{
  const FingerUnderTest& thumb = kFingers[0];
  const FingerUnderTest& index = kFingers[1];
  double flexion_deg = 0.0, abduction_deg = 0.0;

  // Index on the arc 87.50..93.20, centre (76.0586998853, 2.0958343191), R +20
  clamp_target(index, WorkspaceClamp::PreserveFlexion, 90.0, 25.0, flexion_deg, abduction_deg);
  check(std::fabs(flexion_deg - 90.0) < 1e-9, "index 90/25: flexion moved");
  check(std::fabs(abduction_deg - 16.435993004) < 1e-6, "index 90/25: abduction is not 16.436 deg");
  clamp_target(index, WorkspaceClamp::PreserveFlexion, 90.0, -25.0, flexion_deg, abduction_deg);
  check(std::fabs(flexion_deg - 90.0) < 1e-9, "index 90/-25: flexion moved");
  check(std::fabs(abduction_deg + 16.435993004) < 1e-6, "index 90/-25: abduction is not -16.436 deg");

  // The flexion comes back bit for bit
  JointPositionCommand exact(gen2());
  exact.target[4] = 25.0 * kDeg2Rad;
  exact.target[5] = 90.0 * kDeg2Rad;
  exact.clamp(gen2(), WorkspaceClamp::PreserveFlexion);
  check(exact.target[5] == 90.0 * kDeg2Rad, "index 90/25: flexion is not the value sent");

  // Nearest moves the flexion of the same target
  clamp_target(index, WorkspaceClamp::Nearest, 90.0, 25.0, flexion_deg, abduction_deg);
  check(std::fabs(flexion_deg - 90.0) > 0.1, "index 90/25: nearest kept the flexion");

  // Past the flexion limit, onto the limit with zero abduction
  clamp_target(index, WorkspaceClamp::PreserveFlexion, 100.0, 10.0, flexion_deg, abduction_deg);
  check(std::fabs(flexion_deg - kLongFlexionMaxDeg) < 1e-9, "index 100/10: flexion is not 96.2 deg");
  check(std::fabs(abduction_deg) < 1e-9, "index 100/10: abduction is not 0");

  // Thumb on the arc 9.40..48.00, centre (-61.5421725476, 269.2231906892), R -250
  clamp_target(thumb, WorkspaceClamp::PreserveFlexion, 30.0, 50.0, flexion_deg, abduction_deg);
  check(std::fabs(flexion_deg - 30.0) < 1e-9, "thumb 30/50: flexion moved");
  check(std::fabs(abduction_deg - 36.586068447) < 1e-6, "thumb 30/50: abduction is not 36.586 deg");

  // Thumb on the line 58.40..59.00, from 39.43 to 0 deg
  clamp_target(thumb, WorkspaceClamp::PreserveFlexion, 58.7, 30.0, flexion_deg, abduction_deg);
  check(std::fabs(flexion_deg - 58.7) < 1e-9, "thumb 58.7/30: flexion moved");
  check(std::fabs(abduction_deg - 19.715) < 1e-6, "thumb 58.7/30: abduction is not 19.715 deg");

  // An inside point stays in both modes, every slot included
  for (WorkspaceClamp mode : kModes) {
    JointPositionCommand command(gen2());
    for (std::size_t slot = 0; slot < kActiveJointCount; ++slot) command.target[slot] = 20.0 * kDeg2Rad;
    command.target[4] = 10.0 * kDeg2Rad;
    command.target[5] = 40.0 * kDeg2Rad;
    // Long j3 well above its floor
    for (int distal_slot : {6, 9, 12, 15}) command.target[distal_slot] = 40.0 * kDeg2Rad;
    const std::vector<double> before = command.target;
    command.clamp(gen2(), mode);
    check(command.target == before, named("an inside target moved", mode));
  }

  // The default argument is Nearest
  JointPositionCommand defaulted(gen2());
  JointPositionCommand nearest(gen2());
  JointImpedanceCommand defaulted_impedance(gen2());
  for (std::size_t slot = 0; slot < kActiveJointCount; ++slot) {
    defaulted.target[slot] = 90.0 * kDeg2Rad;
    nearest.target[slot] = 90.0 * kDeg2Rad;
    defaulted_impedance.target[slot] = 90.0 * kDeg2Rad;
  }
  defaulted.clamp(gen2());
  nearest.clamp(gen2(), WorkspaceClamp::Nearest);
  defaulted_impedance.clamp(gen2());
  check(defaulted.target == nearest.target, "JointPositionCommand clamp() default is not Nearest");
  check(defaulted_impedance.target == nearest.target, "JointImpedanceCommand clamp() default is not Nearest");
}

// Joints outside the coupled pairs, clamped by the same call to a constant range
void test_independent_joint_limits(WorkspaceClamp mode)
{
  JointPositionCommand command(gen2());
  for (double& value : command.target) value = 200.0 * kDeg2Rad;
  command.clamp(gen2(), mode);
  check(std::fabs(command.target[0] - kThumbJ0MaxDeg * kDeg2Rad) < 1e-12, named("thumb j0 not at max", mode));
  check(std::fabs(command.target[3] - kThumbJ3MaxDeg * kDeg2Rad) < 1e-12, named("thumb j3 not at max", mode));
  for (int base : {4, 7, 10, 13})
    check(std::fabs(command.target[base + 2] - kLongDistalMaxDeg * kDeg2Rad) < 1e-12,
          named("long j3 not at max", mode));

  for (double& value : command.target) value = -50.0 * kDeg2Rad;
  command.clamp(gen2(), mode);
  check(command.target[0] >= -1e-12 && command.target[3] >= -1e-12, named("independent joint below 0", mode));

  // JointImpedanceCommand clamps to the same boundary
  JointImpedanceCommand position_like(gen2());
  JointPositionCommand reference(gen2());
  for (std::size_t slot = 0; slot < kActiveJointCount; ++slot) {
    position_like.target[slot] = 40.0 * kDeg2Rad;
    reference.target[slot]     = 40.0 * kDeg2Rad;
  }
  position_like.clamp(gen2(), mode);
  reference.clamp(gen2(), mode);
  for (std::size_t slot = 0; slot < kActiveJointCount; ++slot)
    check(std::fabs(position_like.target[slot] - reference.target[slot]) < 1e-15,
          named("JointImpedance and JointPosition clamp differently", mode));
}

// Long j3 floor, the closed form of docs 12 section 3.2, checked against IK
void test_long_distal_floor(WorkspaceClamp mode)
{
  // d3 count up to which the clamped j3 still sits on its home stop
  constexpr int kHomeStopCount = 8;
  constexpr std::array<int, 4> kLongBases{4, 7, 10, 13};   // j1 slot of index, middle, ring, baby
  int raised_past_floor = 0, left_below_floor = 0, fingers_differ = 0, checked = 0;
  for (double flexion_deg = -4.0; flexion_deg <= 104.0; flexion_deg += 1.5)
    for (double abduction_deg = -40.0; abduction_deg <= 40.0; abduction_deg += 2.5)
      for (double distal_deg : {-20.0, 0.0}) {
        JointPositionCommand command(gen2());
        for (int base : kLongBases) {
          command.target[base]     = abduction_deg * kDeg2Rad;
          command.target[base + 1] = flexion_deg * kDeg2Rad;
          command.target[base + 2] = distal_deg * kDeg2Rad;
        }
        command.clamp(gen2(), mode);
        std::vector<int> at_clamped;
        ik_joint_to_actuator(HandModel::Gen2, command.target, at_clamped);
        std::vector<double> bent_further = command.target;
        for (int base : kLongBases) bent_further[base + 2] += 0.05 * kDeg2Rad;
        std::vector<int> at_bent_further;
        ik_joint_to_actuator(HandModel::Gen2, bent_further, at_bent_further);
        for (int base : kLongBases) {
          // On a long finger the active slot is the actuator index, d3 = base + 2
          if (command.target[base + 2] > 1e-12 && at_clamped[base + 2] > kHomeStopCount) ++raised_past_floor;
          if (at_bent_further[base + 2] <= 0) ++left_below_floor;
          if (std::fabs(command.target[base + 2] - command.target[kLongBases[0] + 2]) > 1e-12) ++fingers_differ;
          ++checked;
        }
      }
  std::printf("  %s long j3 floor: %d checked\n", to_string(mode), checked);
  if (raised_past_floor) std::printf("  raised past the floor %d times\n", raised_past_floor);
  if (left_below_floor) std::printf("  left below the floor %d times\n", left_below_floor);
  check(raised_past_floor == 0, named("long j3 raised past the d3 home stop", mode));
  check(left_below_floor == 0, named("long j3 left below the d3 home stop", mode));
  check(fingers_differ == 0, named("the four long fingers have different j3 floors", mode));

  // The floor is 5.687 deg at flexion 40 deg and below 0 at 90 deg
  auto clamp_distal = [mode](double flexion_deg, double abduction_deg, double distal_deg) {
    JointPositionCommand command(gen2());
    command.target[4] = abduction_deg * kDeg2Rad;
    command.target[5] = flexion_deg * kDeg2Rad;
    command.target[6] = distal_deg * kDeg2Rad;
    command.clamp(gen2(), mode);
    return command.target[6] / kDeg2Rad;
  };
  check(std::fabs(clamp_distal(40.0, 0.0, 0.0) - 5.687) < 0.01, named("j3 0 not raised to 5.687 deg", mode));
  check(std::fabs(clamp_distal(90.0, 0.0, 0.0)) < 1e-12, named("j3 0 at flexion 90 deg moved", mode));
  check(std::fabs(clamp_distal(40.0, 0.0, 30.0) - 30.0) < 1e-9, named("in-range j3 30 deg moved", mode));
  int ceiling_moved = 0;
  for (double flexion_deg = 0.0; flexion_deg <= 96.0; flexion_deg += 8.0)
    for (double abduction_deg = -30.0; abduction_deg <= 30.0; abduction_deg += 10.0)
      if (std::fabs(clamp_distal(flexion_deg, abduction_deg, 120.0) - kLongDistalMaxDeg) > 1e-9) ++ceiling_moved;
  check(ceiling_moved == 0, named("the long j3 ceiling moves off 80 deg with the pose", mode));

  // Thumb j3 has no floor, 0 stays at any flexion
  JointPositionCommand thumb(gen2());
  thumb.target[1] = 30.0 * kDeg2Rad;
  thumb.clamp(gen2(), mode);
  check(std::fabs(thumb.target[3]) < 1e-12, named("thumb j3 0 moved", mode));
}

}  // namespace

int main()
{
  for (const FingerUnderTest& finger : kFingers) {
    std::printf("[%s]\n", finger.name);
    test_joins_are_continuous(finger);
    for (WorkspaceClamp mode : kModes) test_inside_passes_and_outside_lands_inside(finger, mode);
    test_preserve_flexion_sweep(finger);
    test_projection_is_shortest(finger);
  }
  test_preserve_flexion_known_points();
  for (WorkspaceClamp mode : kModes) {
    test_symmetry_and_known_points(mode);
    test_independent_joint_limits(mode);
    test_long_distal_floor(mode);
  }

  std::printf("joint_clamp test: %s\n", g_failures == 0 ? "OK" : "FAIL");
  return g_failures == 0 ? 0 : 1;
}
