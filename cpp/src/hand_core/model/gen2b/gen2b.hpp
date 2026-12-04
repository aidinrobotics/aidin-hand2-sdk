#pragma once

#include <array>
#include <cstddef>
#include <string_view>

#include <aidin_hand2/types/description.hpp>

#include "types/actuator_constants.hpp"
#include "types/capacity.hpp"

// Every value of the Gen2B hand model, the counts being the lengths of these arrays
namespace aidin_hand2::gen2b
{

// ---------------------------------- Layout ----------------------------------

inline constexpr std::array<Finger, 5> kFingers{Finger::Thumb, Finger::Index, Finger::Middle, Finger::Ring,
                                                Finger::Baby};

inline constexpr std::array<std::string_view, 16> kActuatorNames{
    "thumb_actuator0",  "thumb_actuator1",  "thumb_actuator2",  "thumb_actuator3",
    "index_actuator1",  "index_actuator2",  "index_actuator3",
    "middle_actuator1", "middle_actuator2", "middle_actuator3",
    "ring_actuator1",   "ring_actuator2",   "ring_actuator3",
    "baby_actuator1",   "baby_actuator2",   "baby_actuator3"};

inline constexpr std::array<Finger, 16> kActuatorFingers{
    Finger::Thumb,  Finger::Thumb,  Finger::Thumb,  Finger::Thumb,
    Finger::Index,  Finger::Index,  Finger::Index,
    Finger::Middle, Finger::Middle, Finger::Middle,
    Finger::Ring,   Finger::Ring,   Finger::Ring,
    Finger::Baby,   Finger::Baby,   Finger::Baby};

inline constexpr std::array<std::string_view, 21> kJointNames{
    "thumb_joint0",  "thumb_joint1",  "thumb_joint2",  "thumb_joint3",  "thumb_joint4",
    "index_joint1",  "index_joint2",  "index_joint3",  "index_joint4",
    "middle_joint1", "middle_joint2", "middle_joint3", "middle_joint4",
    "ring_joint1",   "ring_joint2",   "ring_joint3",   "ring_joint4",
    "baby_joint1",   "baby_joint2",   "baby_joint3",   "baby_joint4"};

inline constexpr std::array<Finger, 21> kJointFingers{
    Finger::Thumb,  Finger::Thumb,  Finger::Thumb,  Finger::Thumb,  Finger::Thumb,
    Finger::Index,  Finger::Index,  Finger::Index,  Finger::Index,
    Finger::Middle, Finger::Middle, Finger::Middle, Finger::Middle,
    Finger::Ring,   Finger::Ring,   Finger::Ring,   Finger::Ring,
    Finger::Baby,   Finger::Baby,   Finger::Baby,   Finger::Baby};

// The joint index of each active joint, in the order of joint commands
inline constexpr std::array<std::size_t, 16> kActiveJoints{0, 1, 2, 3, 5, 6, 7, 9, 10, 11, 13, 14, 15, 17, 18, 19};

// The joint4 of each finger, which follows the joint before it
inline constexpr std::array<std::size_t, 5> kPassiveJoints{4, 8, 12, 16, 20};

// Per joint, in deg
inline constexpr std::array<double, 21> kJointLowerDeg{
    0.0,   0.0, -44.5, 0.0,  0.0,
    -30.0, 0.0, 0.0,   0.0,
    -30.0, 0.0, 0.0,   0.0,
    -30.0, 0.0, 0.0,   0.0,
    -30.0, 0.0, 0.0,   0.0};

inline constexpr std::array<double, 21> kJointUpperDeg{
    108.8, 59.0, 44.5, 75.0, 84.8,
    30.0,  96.2, 80.0, 90.6,
    30.0,  96.2, 80.0, 90.6,
    30.0,  96.2, 80.0, 90.6,
    30.0,  96.2, 80.0, 90.6};

// The CAN frames in the order the link health reports them
inline constexpr std::array<std::string_view, 12> kFrameNames{
    "position", "velocity", "current", "status_word", "thumb", "index",
    "middle",   "ring",     "baby",    "palm1_upper", "palm1_lower", "palm2"};

inline constexpr std::array<TactileArea, 6> kTactileAreas{TactileArea::Thumb, TactileArea::Index,
                                                          TactileArea::Middle, TactileArea::Ring,
                                                          TactileArea::Baby, TactileArea::Palm};

inline constexpr std::array<std::size_t, 6> kTactileAreaSizes{17, 17, 17, 17, 17, 58};

// Fingertip positions as xyz, and the thumb 6-D pose with 4 fingertip positions
inline constexpr std::size_t kTaskLength         = 15;
inline constexpr std::size_t kOrientedTaskLength = 18;

inline constexpr double kControlPeriodMs = 2.0;

// --------------------------------- Control ----------------------------------

// Nm/rad per active joint at stiffness 1, thumb j0..j3 then j1..j3 of each long finger
// Thumb j1 and j2 are a quarter of Gen2's, the long finger j3 is computed from the pose
inline constexpr std::array<double, kActiveJointCount> kHardStiffness{
    27.4, 15.0, 2.9, 14.5, 5.33, 20.1, 0.0, 5.33, 20.1, 0.0, 5.33, 20.1, 0.0, 5.33, 20.1, 0.0};

// The stiffness JointImpedanceConfig(description) puts on every active joint, 0..1 of kHardStiffness
inline constexpr double kDefaultStiffness = 0.8;

inline constexpr ActuatorConstants kActuator{
    1024.0,   // 256 CPT x 4 on the motor shaft
    3.62e-3,  // Nm/A
    0.4,      // A
    3.3e-9,   // kg m^2
};

}  // namespace aidin_hand2::gen2b
