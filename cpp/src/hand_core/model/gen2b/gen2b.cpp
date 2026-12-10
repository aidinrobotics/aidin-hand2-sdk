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

  d.actuator_names.assign(gen2b::kActuatorNames.begin(), gen2b::kActuatorNames.end());
  d.joint_names.assign(gen2b::kJointNames.begin(), gen2b::kJointNames.end());
  d.receive_names.assign(gen2b::kFrameNames.begin(), gen2b::kFrameNames.end());
  d.transmit_names.assign(gen2b::kTransmitNames.begin(), gen2b::kTransmitNames.end());
  d.fingers.assign(gen2b::kFingers.begin(), gen2b::kFingers.end());
  d.actuator_finger.assign(gen2b::kActuatorFingers.begin(), gen2b::kActuatorFingers.end());
  d.joint_finger.assign(gen2b::kJointFingers.begin(), gen2b::kJointFingers.end());
  d.active_joints.assign(gen2b::kActiveJoints.begin(), gen2b::kActiveJoints.end());
  d.passive_joints.assign(gen2b::kPassiveJoints.begin(), gen2b::kPassiveJoints.end());
  d.tactile_areas.assign(gen2b::kTactileAreas.begin(), gen2b::kTactileAreas.end());
  d.tactile_area_sizes.assign(gen2b::kTactileAreaSizes.begin(), gen2b::kTactileAreaSizes.end());
  return d;
}

const HandDescription& description()
{
  static const HandDescription layout = make_description();
  return layout;
}

}  // namespace

constexpr ModelComposition kGen2BComposition{kinematics::gen2b::kSolver, gen2b::kHardStiffness, gen2b::kActuator,
                                             gen2b::kDefaultStiffness, gen2b::kTaskLength, gen2b::kOrientedTaskLength,
                                             gen2b::kJointLowerDeg, gen2b::kJointUpperDeg, gen2b::kControlPeriodMs,
                                             &description};

}  // namespace aidin_hand2
