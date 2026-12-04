// Gen2's HandDescription and ModelComposition, from the values in gen2.hpp

#include "hand_core/model/gen2/gen2.hpp"

#include <numeric>
#include <string>

#include "hand_core/kinematics/gen2/kinematics.hpp"
#include "hand_core/model/model_composition.hpp"

namespace aidin_hand2
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

HandDescription make_description()
{
  HandDescription d{};
  d.model = HandModel::Gen2;

  d.actuator_count      = gen2::kActuatorNames.size();
  d.joint_count         = gen2::kJointNames.size();
  d.active_joint_count  = gen2::kActiveJoints.size();
  d.finger_count        = gen2::kFingers.size();
  d.taxel_count =
      std::accumulate(gen2::kTactileAreaSizes.begin(), gen2::kTactileAreaSizes.end(), std::size_t{0});
  d.task_count          = gen2::kTaskLength;
  d.oriented_task_count = gen2::kOrientedTaskLength;

  d.actuator_names.assign(gen2::kActuatorNames.begin(), gen2::kActuatorNames.end());
  d.joint_names.assign(gen2::kJointNames.begin(), gen2::kJointNames.end());
  d.frame_names.assign(gen2::kFrameNames.begin(), gen2::kFrameNames.end());
  d.fingers.assign(gen2::kFingers.begin(), gen2::kFingers.end());
  d.actuator_finger.assign(gen2::kActuatorFingers.begin(), gen2::kActuatorFingers.end());
  d.joint_finger.assign(gen2::kJointFingers.begin(), gen2::kJointFingers.end());
  d.active_joints.assign(gen2::kActiveJoints.begin(), gen2::kActiveJoints.end());
  d.passive_joints.assign(gen2::kPassiveJoints.begin(), gen2::kPassiveJoints.end());
  d.tactile_areas.assign(gen2::kTactileAreas.begin(), gen2::kTactileAreas.end());
  d.tactile_area_sizes.assign(gen2::kTactileAreaSizes.begin(), gen2::kTactileAreaSizes.end());
  for (double deg : gen2::kJointLowerDeg) d.joint_lower_rad.push_back(deg * kPi / 180.0);
  for (double deg : gen2::kJointUpperDeg) d.joint_upper_rad.push_back(deg * kPi / 180.0);

  d.count_per_revolution = gen2::kActuator.count_per_revolution;
  d.rated_current_A      = gen2::kActuator.rated_current_A;
  d.control_period_ms    = gen2::kControlPeriodMs;
  return d;
}

const HandDescription& description()
{
  static const HandDescription layout = make_description();
  return layout;
}

}  // namespace

constexpr ModelComposition kGen2Composition{kinematics::gen2::kSolver, gen2::kHardStiffness, gen2::kActuator,
                                            gen2::kDefaultStiffness, &description};

}  // namespace aidin_hand2
