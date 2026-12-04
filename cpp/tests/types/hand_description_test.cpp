// HandDescription: the counts, names, finger membership, tactile areas and limits of each hand model
// Gen2 and Gen2B differ only in the model, since their kinematics differ and their layout does not

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <string>
#include <vector>

#include <aidin_hand2/aidin_hand2.hpp>

#include "hand_core/comms/canfd/protocol.hpp"
#include "hand_core/hand_core.hpp"
#include "hand_core/kinematics/kinematics.hpp"
#include "hand_core/model/model_composition.hpp"
#include "types/hand_snapshot.hpp"

namespace aidin_hand2::test
{
// Reads the control loop period, a friend in hand_core.hpp
struct HandCoreTestPeer {
  static long period_nanoseconds() { return HandCore::kPeriodNanoseconds; }
};
}  // namespace aidin_hand2::test

namespace
{

using namespace aidin_hand2;

int g_failures = 0;

void check(bool ok, const std::string& what)
{
  if (!ok) {
    std::printf("FAIL: %s\n", what.c_str());
    ++g_failures;
  }
}

constexpr double kPi = 3.14159265358979323846;

double rad(double deg) { return deg * kPi / 180.0; }

bool near(const std::vector<double>& actual, const std::vector<double>& expected)
{
  if (actual.size() != expected.size()) return false;
  for (std::size_t i = 0; i < actual.size(); ++i) {
    if (std::fabs(actual[i] - expected[i]) > 1e-12) return false;
  }
  return true;
}

std::vector<Finger> repeated(std::initializer_list<std::pair<Finger, std::size_t>> runs)
{
  std::vector<Finger> out;
  for (const auto& [finger, count] : runs) out.insert(out.end(), count, finger);
  return out;
}

void check_counts(const HandDescription& description, const std::string& model)
{
  check(description.actuator_count == 16, model + " actuator_count");
  check(description.joint_count == 21, model + " joint_count");
  check(description.active_joint_count == 16, model + " active_joint_count");
  check(description.finger_count == 5, model + " finger_count");
  check(description.taxel_count == 143, model + " taxel_count");
  check(description.task_count == 15, model + " task_count");
  check(description.oriented_task_count == 18, model + " oriented_task_count");
  check(description.control_period_ms == 2.0, model + " control_period_ms");
  check(description.count_per_revolution == 1024.0, model + " count_per_revolution");
  check(description.rated_current_A == 0.4, model + " rated_current_A");
}

void check_names(const HandDescription& description, const std::string& model)
{
  check(description.actuator_names.size() == 16 && description.actuator_names.front() == "thumb_actuator0" &&
            description.actuator_names[4] == "index_actuator1" && description.actuator_names.back() == "baby_actuator3",
        model + " actuator_names");
  check(description.joint_names.size() == 21 && description.joint_names.front() == "thumb_joint0" &&
            description.joint_names[4] == "thumb_joint4" && description.joint_names[5] == "index_joint1" &&
            description.joint_names.back() == "baby_joint4",
        model + " joint_names");
  const std::vector<std::string> frames{"position", "velocity", "current", "status_word", "thumb", "index",
                                        "middle", "ring", "baby", "palm1_upper", "palm1_lower", "palm2"};
  check(description.frame_names == frames, model + " frame_names");
}

void check_membership(const HandDescription& description, const std::string& model)
{
  check(description.fingers ==
            std::vector<Finger>{Finger::Thumb, Finger::Index, Finger::Middle, Finger::Ring, Finger::Baby},
        model + " fingers");
  check(description.actuator_finger ==
            repeated({{Finger::Thumb, 4}, {Finger::Index, 3}, {Finger::Middle, 3}, {Finger::Ring, 3}, {Finger::Baby, 3}}),
        model + " actuator_finger");
  check(description.joint_finger ==
            repeated({{Finger::Thumb, 5}, {Finger::Index, 4}, {Finger::Middle, 4}, {Finger::Ring, 4}, {Finger::Baby, 4}}),
        model + " joint_finger");
  check(description.active_joints == std::vector<std::size_t>{0, 1, 2, 3, 5, 6, 7, 9, 10, 11, 13, 14, 15, 17, 18, 19},
        model + " active_joints");
  check(description.passive_joints == std::vector<std::size_t>{4, 8, 12, 16, 20}, model + " passive_joints");
  check(description.tactile_areas == std::vector<TactileArea>{TactileArea::Thumb, TactileArea::Index,
                                                               TactileArea::Middle, TactileArea::Ring,
                                                               TactileArea::Baby, TactileArea::Palm},
        model + " tactile_areas");
  check(description.tactile_area_sizes == std::vector<std::size_t>{17, 17, 17, 17, 17, 58},
        model + " tactile_area_sizes");
}

void check_limits(const HandDescription& description, const std::string& model)
{
  std::vector<double> lower{rad(0), rad(0), rad(-44.5), rad(0), rad(0)};
  std::vector<double> upper{rad(108.8), rad(59), rad(44.5), rad(75), rad(84.8)};
  for (int finger = 0; finger < 4; ++finger) {
    lower.insert(lower.end(), {rad(-30), rad(0), rad(0), rad(0)});
    upper.insert(upper.end(), {rad(30), rad(96.2), rad(80), rad(90.6)});
  }
  check(near(description.joint_lower_rad, lower), model + " joint_lower_rad");
  check(near(description.joint_upper_rad, upper), model + " joint_upper_rad");
}

void check_consistency(const HandDescription& description, const std::string& model)
{
  check(description.actuator_names.size() == description.actuator_count &&
            description.actuator_finger.size() == description.actuator_count,
        model + " actuator vectors follow actuator_count");
  check(description.joint_names.size() == description.joint_count &&
            description.joint_finger.size() == description.joint_count &&
            description.joint_lower_rad.size() == description.joint_count &&
            description.joint_upper_rad.size() == description.joint_count,
        model + " joint vectors follow joint_count");
  check(description.active_joints.size() == description.active_joint_count,
        model + " active_joints follows active_joint_count");
  check(description.fingers.size() == description.finger_count, model + " fingers follows finger_count");

  std::vector<int> seen(description.joint_count, 0);
  bool split = true;
  for (const std::vector<std::size_t>* joints : {&description.active_joints, &description.passive_joints}) {
    for (std::size_t j : *joints) {
      if (j < seen.size()) {
        ++seen[j];
      } else {
        split = false;
      }
    }
  }
  for (int count : seen) split = split && count == 1;
  check(split, model + " active and passive joints split every joint once");

  std::size_t taxels = 0;
  for (std::size_t size : description.tactile_area_sizes) taxels += size;
  check(description.tactile_area_sizes.size() == description.tactile_areas.size() && taxels == description.taxel_count,
        model + " tactile areas cover taxel_count");

  // TactileState holds one slot per TactileArea value, so an area past them would read empty
  const TactileState tactile(description);
  bool areas = description.tactile_area_sizes.size() == description.tactile_areas.size();
  for (std::size_t i = 0; areas && i < description.tactile_areas.size(); ++i) {
    const TactileArea area = description.tactile_areas[i];
    areas = tactile[area].size() == description.tactile_area_sizes[i] &&
            std::count(description.tactile_areas.begin(), description.tactile_areas.end(), area) == 1;
  }
  check(areas, model + " each tactile area is listed once and reads its own size");
}

// The table is written apart from the internal constants, so the two are compared here
void check_against_internal(const HandDescription& description, const std::string& model)
{
  const ModelComposition& composition = composition_of(description.model);
  check(&composition.description() == &description, model + " composition gives the description");
  check(description.count_per_revolution == composition.actuator.count_per_revolution,
        model + " count_per_revolution as inside");
  check(description.rated_current_A == composition.actuator.rated_current_A, model + " rated_current_A as inside");
  check(description.control_period_ms * 1e6 == static_cast<double>(test::HandCoreTestPeer::period_nanoseconds()),
        model + " control_period_ms is the loop period");
  bool frames = description.frame_names.size() == canfd::kStateFrameCount;
  for (std::size_t i = 0; frames && i < canfd::kStateFrameCount; ++i) {
    frames = description.frame_names[i] == canfd::to_string(static_cast<canfd::StateFrame>(i));
  }
  check(frames, model + " frame_names as the protocol names them");
}

void test_model(HandModel model, const std::string& name)
{
  const HandDescription& description = get_description(model);
  check(description.model == model, name + " model");
  check(&description == &get_description(model), name + " one object per model");
  check_counts(description, name);
  check_names(description, name);
  check_membership(description, name);
  check_limits(description, name);
  check_consistency(description, name);
  check_against_internal(description, name);
}

// The realtime path holds every model in fixed arrays, so no description may count past them
// Walks every HandModel value up to the first one get_description() refuses, so a new model is in
void test_within_capacity()
{
  int models = 0;
  for (int value = 0;; ++value) {
    const HandDescription* description = nullptr;
    try {
      description = &get_description(static_cast<HandModel>(value));
    } catch (const Exception&) {
      break;
    }
    ++models;
    const std::string name = "model " + std::to_string(value);
    check(description->actuator_count <= kActuatorCount, name + " actuators fit");
    check(description->joint_count <= kJointCount, name + " joints fit");
    check(description->active_joint_count <= kActiveJointCount, name + " active joints fit");
    check(description->finger_count <= kFingerCount, name + " fingers fit");
    check(description->taxel_count <= kTaxelCapacity, name + " taxels fit");
    check(description->frame_names.size() <= kFrameCapacity, name + " frames fit");
    check(description->task_count <= static_cast<std::size_t>(kinematics::TASK_NUM), name + " tasks fit");
    check(description->oriented_task_count <= static_cast<std::size_t>(kinematics::ORIENTED_TASK_NUM),
          name + " oriented tasks fit");
  }
  check(models == 2, "two models are described, got " + std::to_string(models));
}

void test_invalid_model()
{
  try {
    (void)get_description(static_cast<HandModel>(7));
    check(false, "an invalid model throws");
  } catch (const Exception& error) {
    check(error.code() == 103, "an invalid model throws E103");
    check(std::string(error.what()) ==
              "[E103] cannot get description: hand_model must be HandModel::Gen2 or HandModel::Gen2B",
          "an invalid model message");
  }
}

void test_hand_keeps_description()
{
  HandManager manager;
  Hand hand = manager.create(HandConfig{"ah2_no_such_iface", HandSide::Right, HandModel::Gen2B});
  check(hand.get_description().model == HandModel::Gen2B, "the hand gives its model's description");
  manager.destroy(hand);
  check(hand.get_description().model == HandModel::Gen2B, "the description stays after destroy");
}

void test_to_string()
{
  check(std::string(to_string(Finger::Baby)) == "Baby", "to_string(Finger::Baby)");
  check(std::string(to_string(TactileArea::Palm)) == "Palm", "to_string(TactileArea::Palm)");
  check(std::string(to_string(static_cast<TactileArea>(99))) == "Unknown", "to_string of an unknown area");
}

}  // namespace

int main()
{
  test_model(HandModel::Gen2, "Gen2");
  test_model(HandModel::Gen2B, "Gen2B");
  test_within_capacity();
  test_invalid_model();
  test_hand_keeps_description();
  test_to_string();
  if (g_failures == 0) {
    std::printf("hand_description_test: PASS\n");
  }
  return g_failures;
}
