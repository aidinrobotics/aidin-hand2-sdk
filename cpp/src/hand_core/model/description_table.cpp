// The HandDescription of each hand model
// Kept apart from the kinematics, so that a build without the prebuilt archives can compile it

#include <string>

#include <aidin_hand2/types/description.hpp>
#include <aidin_hand2/types/error.hpp>
#include <aidin_hand2/types/error_codes.hpp>

#include "hand_core/model/description_table.hpp"

namespace aidin_hand2
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

double rad(double deg) { return deg * kPi / 180.0; }

// The layout Gen2 and Gen2B share, their kinematics alone differing
HandDescription five_finger_layout(HandModel model)
{
  HandDescription d{};
  d.model = model;

  d.actuator_count      = 16;
  d.joint_count         = 21;
  d.active_joint_count  = 16;
  d.finger_count        = 5;
  d.taxel_count         = 143;
  d.task_count          = 15;
  d.oriented_task_count = 18;

  d.fingers = {Finger::Thumb, Finger::Index, Finger::Middle, Finger::Ring, Finger::Baby};

  // Thumb: actuators 0..3, joints 0..4 with the passive joint4, joint limits in deg
  for (int i = 0; i <= 3; ++i) d.actuator_names.push_back("thumb_actuator" + std::to_string(i));
  d.actuator_finger.insert(d.actuator_finger.end(), 4, Finger::Thumb);
  for (int i = 0; i <= 4; ++i) d.joint_names.push_back("thumb_joint" + std::to_string(i));
  d.joint_finger.insert(d.joint_finger.end(), 5, Finger::Thumb);
  d.active_joints  = {0, 1, 2, 3};
  d.passive_joints = {4};
  d.joint_lower_rad = {rad(0), rad(0), rad(-44.5), rad(0), rad(0)};
  d.joint_upper_rad = {rad(108.8), rad(59), rad(44.5), rad(75), rad(84.8)};

  // Each long finger: actuators 1..3, joints 1..4 with the passive joint4
  const struct {
    const char* name;
    Finger finger;
  } long_fingers[] = {{"index", Finger::Index}, {"middle", Finger::Middle}, {"ring", Finger::Ring},
                      {"baby", Finger::Baby}};
  for (const auto& long_finger : long_fingers) {
    const std::string name = long_finger.name;
    for (int i = 1; i <= 3; ++i) d.actuator_names.push_back(name + "_actuator" + std::to_string(i));
    d.actuator_finger.insert(d.actuator_finger.end(), 3, long_finger.finger);
    const std::size_t first_joint = d.joint_names.size();
    for (int i = 1; i <= 4; ++i) d.joint_names.push_back(name + "_joint" + std::to_string(i));
    d.joint_finger.insert(d.joint_finger.end(), 4, long_finger.finger);
    for (std::size_t i = 0; i < 3; ++i) d.active_joints.push_back(first_joint + i);
    d.passive_joints.push_back(first_joint + 3);
    d.joint_lower_rad.insert(d.joint_lower_rad.end(), {rad(-30), rad(0), rad(0), rad(0)});
    d.joint_upper_rad.insert(d.joint_upper_rad.end(), {rad(30), rad(96.2), rad(80), rad(90.6)});
  }

  d.frame_names = {"position", "velocity", "current", "status_word", "thumb", "index",
                   "middle", "ring", "baby", "palm1_upper", "palm1_lower", "palm2"};

  d.tactile_areas = {TactileArea::Thumb, TactileArea::Index, TactileArea::Middle,
                     TactileArea::Ring, TactileArea::Baby, TactileArea::Palm};
  d.tactile_area_sizes = {17, 17, 17, 17, 17, 58};

  d.count_per_revolution = 1024.0;
  d.rated_current_A      = 0.4;
  d.control_period_ms    = 2.0;
  return d;
}

}  // namespace

const HandDescription* find_description(HandModel model) noexcept
{
  static const HandDescription gen2  = five_finger_layout(HandModel::Gen2);
  static const HandDescription gen2b = five_finger_layout(HandModel::Gen2B);
  switch (model) {
    case HandModel::Gen2: return &gen2;
    case HandModel::Gen2B: return &gen2b;
  }
  return nullptr;
}

const HandDescription& get_description(HandModel model)
{
  if (const HandDescription* description = find_description(model)) return *description;
  throw Exception(error_code::kHandModelInvalid, std::string("cannot get description: ") + kHandModelChoices);
}

}  // namespace aidin_hand2
