#include "hand_core/controllers/joint_position_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "types/actuator_constants.hpp"

namespace aidin_hand2::controllers
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

// FK joints without each digit's passive q4
std::array<double, kActiveJointCount> active_joints_of(
    const std::array<double, kJointCount>& joints)
{
  std::array<double, kActiveJointCount> active{};
  active[0]  = joints[0];   // thumb  q0
  active[1]  = joints[1];   // thumb  q1
  active[2]  = joints[2];   // thumb  q2
  active[3]  = joints[3];   // thumb  q3
  active[4]  = joints[5];   // index  q1
  active[5]  = joints[6];   // index  q2
  active[6]  = joints[7];   // index  q3
  active[7]  = joints[9];   // middle q1
  active[8]  = joints[10];  // middle q2
  active[9]  = joints[11];  // middle q3
  active[10] = joints[13];  // ring   q1
  active[11] = joints[14];  // ring   q2
  active[12] = joints[15];  // ring   q3
  active[13] = joints[17];  // baby   q1
  active[14] = joints[18];  // baby   q2
  active[15] = joints[19];  // baby   q3
  return active;
}

// Matched-pole low-pass coefficient, 1 for cutoff <= 0
double lowpass_alpha(double cutoff_freq, double dt_seconds)
{
  if (!(cutoff_freq > 0.0)) return 1.0;
  return 1.0 - std::exp(-dt_seconds * 2.0 * kPi * cutoff_freq);
}

}  // namespace

JointPositionController::JointPositionController(long period_nanoseconds, const kinematics::Solver& solver)
: solver_(solver),
  dt_seconds_(static_cast<double>(period_nanoseconds) / 1e9)
{
  reset();
}

void JointPositionController::reset()
{
  held_.fill(std::numeric_limits<double>::quiet_NaN());
}

void JointPositionController::compute(const JointPositionTarget& command,
                                      const JointPositionConfig& config,
                                      const HandSnapshot& state, canfd::CommandFrames& frames)
{
  if (config.cutoff_freq != cutoff_freq_) {
    cutoff_freq_ = config.cutoff_freq;
    alpha_       = lowpass_alpha(cutoff_freq_, dt_seconds_);
  }
  const double deadband = config.filter_enabled ? config.deadband : 0.0;
  const double alpha    = config.filter_enabled ? alpha_ : 1.0;

  const std::array<double, kActiveJointCount> measured = active_joints_of(state.joints.position_rad);

  std::array<double, kActiveJointCount> filtered{};
  for (std::size_t i = 0; i < kActiveJointCount; ++i) {
    // Seed from the measured pose on entry, from the target where FK gave NaN
    if (std::isnan(held_[i])) {
      const double seed = std::isfinite(measured[i]) ? measured[i] : command.target[i];
      held_[i] = seed;
      section_[i].fill(seed);
    }

    // Send-on-delta deadband, dropping a target within one band of the last accepted one
    if (std::abs(command.target[i] - held_[i]) >= deadband) held_[i] = command.target[i];

    // 3rd-order low-pass as first-order sections in cascade, alpha 1 passing the target through
    if (alpha >= 1.0) {
      section_[i].fill(held_[i]);
    } else {
      section_[i][0] += alpha * (held_[i]       - section_[i][0]);
      section_[i][1] += alpha * (section_[i][0] - section_[i][1]);
      section_[i][2] += alpha * (section_[i][1] - section_[i][2]);
    }
    filtered[i] = section_[i][2];
  }

  std::array<int, kActuatorCount> actuator_cnt{};
  solver_.ik_joint_to_actuator(filtered, actuator_cnt);

  for (std::size_t i = 0; i < kActuatorCount; ++i) {
    frames.mode_of_operation[i] = canfd::mode_of_operation::kCSP;
    frames.target_position[i]   = static_cast<std::int32_t>(std::max(actuator_cnt[i], kMinTargetCount));
  }
}

}  // namespace aidin_hand2::controllers
