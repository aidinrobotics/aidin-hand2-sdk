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

  d.actuator_names.assign(gen2::kActuatorNames.begin(), gen2::kActuatorNames.end());
  d.joint_names.assign(gen2::kJointNames.begin(), gen2::kJointNames.end());
  d.receive_names.assign(gen2::kFrameNames.begin(), gen2::kFrameNames.end());
  d.transmit_names.assign(gen2::kTransmitNames.begin(), gen2::kTransmitNames.end());
  d.fingers.assign(gen2::kFingers.begin(), gen2::kFingers.end());
  d.actuator_finger.assign(gen2::kActuatorFingers.begin(), gen2::kActuatorFingers.end());
  d.joint_finger.assign(gen2::kJointFingers.begin(), gen2::kJointFingers.end());
  d.active_joints.assign(gen2::kActiveJoints.begin(), gen2::kActiveJoints.end());
  d.passive_joints.assign(gen2::kPassiveJoints.begin(), gen2::kPassiveJoints.end());
  d.tactile_areas.assign(gen2::kTactileAreas.begin(), gen2::kTactileAreas.end());
  d.tactile_area_sizes.assign(gen2::kTactileAreaSizes.begin(), gen2::kTactileAreaSizes.end());
  return d;
}

const HandDescription& description()
{
  static const HandDescription layout = make_description();
  return layout;
}

}  // namespace

constexpr ModelComposition kGen2Composition{kinematics::gen2::kSolver, gen2::kHardStiffness, gen2::kActuator,
                                            gen2::kDefaultStiffness, gen2::kTaskLength, gen2::kOrientedTaskLength,
                                            gen2::kJointLowerDeg, gen2::kJointUpperDeg, gen2::kControlPeriodMs,
                                            &description};

}  // namespace aidin_hand2
