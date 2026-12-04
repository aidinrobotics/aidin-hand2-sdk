// Gen2B's HandDescription and ModelComposition, from the values in gen2b.hpp

#include "hand_core/model/gen2b/gen2b.hpp"

#include <numeric>
#include <string>

#include "hand_core/kinematics/gen2b/kinematics.hpp"
#include "hand_core/model/model_composition.hpp"

namespace aidin_hand2
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

HandDescription make_description()
{
  HandDescription d{};
  d.model = HandModel::Gen2B;

  d.actuator_count      = gen2b::kActuatorNames.size();
  d.joint_count         = gen2b::kJointNames.size();
  d.active_joint_count  = gen2b::kActiveJoints.size();
  d.finger_count        = gen2b::kFingers.size();
  d.taxel_count =
      std::accumulate(gen2b::kTactileAreaSizes.begin(), gen2b::kTactileAreaSizes.end(), std::size_t{0});
  d.task_count          = gen2b::kTaskLength;
  d.oriented_task_count = gen2b::kOrientedTaskLength;

  d.actuator_names.assign(gen2b::kActuatorNames.begin(), gen2b::kActuatorNames.end());
  d.joint_names.assign(gen2b::kJointNames.begin(), gen2b::kJointNames.end());
  d.frame_names.assign(gen2b::kFrameNames.begin(), gen2b::kFrameNames.end());
  d.fingers.assign(gen2b::kFingers.begin(), gen2b::kFingers.end());
  d.actuator_finger.assign(gen2b::kActuatorFingers.begin(), gen2b::kActuatorFingers.end());
  d.joint_finger.assign(gen2b::kJointFingers.begin(), gen2b::kJointFingers.end());
  d.active_joints.assign(gen2b::kActiveJoints.begin(), gen2b::kActiveJoints.end());
  d.passive_joints.assign(gen2b::kPassiveJoints.begin(), gen2b::kPassiveJoints.end());
  d.tactile_areas.assign(gen2b::kTactileAreas.begin(), gen2b::kTactileAreas.end());
  d.tactile_area_sizes.assign(gen2b::kTactileAreaSizes.begin(), gen2b::kTactileAreaSizes.end());
  for (double deg : gen2b::kJointLowerDeg) d.joint_lower_rad.push_back(deg * kPi / 180.0);
  for (double deg : gen2b::kJointUpperDeg) d.joint_upper_rad.push_back(deg * kPi / 180.0);

  d.count_per_revolution = gen2b::kActuator.count_per_revolution;
  d.rated_current_A      = gen2b::kActuator.rated_current_A;
  d.control_period_ms    = gen2b::kControlPeriodMs;
  return d;
}

const HandDescription& description()
{
  static const HandDescription layout = make_description();
  return layout;
}

}  // namespace

constexpr ModelComposition kGen2BComposition{kinematics::gen2b::kSolver, gen2b::kHardStiffness, gen2b::kActuator,
                                             gen2b::kDefaultStiffness, &description};

}  // namespace aidin_hand2
