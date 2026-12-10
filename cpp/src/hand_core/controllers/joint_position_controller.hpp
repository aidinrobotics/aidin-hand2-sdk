#pragma once

#include <array>

#include <aidin_hand2/types/command.hpp>
#include <aidin_hand2/types/config.hpp>
#include <aidin_hand2/types/description.hpp>
#include <aidin_hand2/types/state.hpp>
#include "hand_core/comms/canfd/protocol.hpp"
#include "hand_core/kinematics/kinematics.hpp"
#include "types/hand_command.hpp"

namespace aidin_hand2::controllers
{

// Joint position through IK, sent as CSP
// target -> deadband -> low-pass -> IK -> counts of kMinTargetCount or more
class JointPositionController
{
 public:
  JointPositionController(long period_nanoseconds, const kinematics::Solver& solver);

  // Fills mode_of_operation and target_position in frames
  void compute(const JointPositionTarget& command,
               const JointPositionConfig& config, const HandSnapshot& state,
               canfd::CommandFrames& frames);

  // Next entry starts from the measured pose
  void reset();

 private:
  const kinematics::Solver& solver_;
  const double dt_seconds_;

  // The cutoff alpha_ was derived from, -1 forcing the first derivation
  double cutoff_freq_{-1.0};
  double alpha_{1.0};

  // rad, NaN in held_ = unset: the next compute seeds both from the measured pose
  std::array<double, kActiveJointCount> held_{};
  std::array<std::array<double, 3>, kActiveJointCount> section_{};
};

}  // namespace aidin_hand2::controllers
