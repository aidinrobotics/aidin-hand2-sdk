#pragma once

#include <array>

#include <aidin_hand2/types/command.hpp>
#include <aidin_hand2/types/config.hpp>
#include <aidin_hand2/types/description.hpp>
#include <aidin_hand2/types/state.hpp>
#include "hand_core/comms/canfd/protocol.hpp"
#include "hand_core/kinematics/kinematics.hpp"
#include "types/actuator_constants.hpp"
#include "types/hand_command.hpp"

namespace aidin_hand2::controllers
{

// Row-major, the row axis named at each use
using JointJacobian = std::array<double, kActiveJointCount * kActuatorCount>;

// Nm per active joint, K * (target - position) - c * velocity
//   K                hard stiffness times stiffness 0..1, the long finger j3 from the pose
//   c                2 * damping ratio * sqrt(K * inertia)
//   count_per_joint  count per rad, row actuator
std::array<double, kActiveJointCount> joint_impedance_torque(
    const std::array<double, kActiveJointCount>& hard_stiffness, const ActuatorConstants& actuator,
    const std::array<double, kActiveJointCount>& target, const std::array<double, kActiveJointCount>& position,
    const std::array<double, kActiveJointCount>& velocity, const std::array<double, kActiveJointCount>& stiffness,
    const JointJacobian& count_per_joint);

// Effort per actuator for joint torques, before the max_effort clamp
// joint_per_count is rad per count, row joint
std::array<double, kActuatorCount> joint_torque_to_effort(
    const ActuatorConstants& actuator, const std::array<double, kActiveJointCount>& torque,
    const JointJacobian& joint_per_count);

// Joint space impedance at the FK pose, sent as CST
// target -> low-pass -> velocity limit -> off hard stop -> joint torque -> effort
class JointImpedanceController
{
 public:
  JointImpedanceController(long period_nanoseconds, const kinematics::Solver& solver,
                           const std::array<double, kActiveJointCount>& hard_stiffness,
                           const ActuatorConstants& actuator);

  // Fills mode_of_operation and target_effort in frames
  void compute(const JointImpedanceTarget& command,
               const JointImpedanceSettings& config, const HandSnapshot& state,
               const std::array<double, kActuatorCount>& max_effort, canfd::CommandFrames& frames);

  // Next entry starts the target from the measured pose and the stiffness at its setting
  void reset();

 private:
  // rad, command_target through the low-pass, the velocity limit and off the hard stop
  std::array<double, kActiveJointCount> filtered_target(
      const std::array<double, kActiveJointCount>& command_target,
      const JointImpedanceSettings& config,
      const std::array<double, kActiveJointCount>& measured);

  const kinematics::Solver& solver_;

  // Nm/rad at stiffness 1
  const std::array<double, kActiveJointCount> hard_stiffness_;

  const ActuatorConstants actuator_;
  const double dt_seconds_;

  // Per cycle share of the way to a new stiffness
  const double stiffness_alpha_;

  // The cutoff alpha_ was derived from, -1 forcing the first derivation
  double cutoff_freq_{-1.0};
  double alpha_{1.0};

  // rad, NaN = unset: the next compute seeds it and section_ from the measured pose
  std::array<double, kActiveJointCount> target_{};
  std::array<std::array<double, 3>, kActiveJointCount> section_{};

  // 0..1, NaN = unset: the next compute starts it at the setting
  std::array<double, kActiveJointCount> stiffness_{};
};

}  // namespace aidin_hand2::controllers
