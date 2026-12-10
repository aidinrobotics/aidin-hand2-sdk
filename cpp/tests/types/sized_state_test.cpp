// The public state and diagnostics take their sizes from a HandDescription
// Tactile: one buffer read by area through Taxels, never from a temporary

#include <cmath>
#include <cstdio>
#include <string>
#include <type_traits>
#include <utility>

#include <aidin_hand2/aidin_hand2.hpp>

#include "types/hand_snapshot.hpp"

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

bool ends_with(const std::string& text, const std::string& tail)
{
  return text.size() >= tail.size() && text.compare(text.size() - tail.size(), tail.size(), tail) == 0;
}

// A view from a temporary TactileState must not compile
template <class T, class = void>
struct can_take_area : std::false_type {};
template <class T>
struct can_take_area<T, std::void_t<decltype(std::declval<T>()[TactileArea::Palm])>> : std::true_type {};

template <class T, class = void>
struct can_take_finger : std::false_type {};
template <class T>
struct can_take_finger<T, std::void_t<decltype(std::declval<T>()[Finger::Index])>> : std::true_type {};

template <class T, class = void>
struct can_begin : std::false_type {};
template <class T>
struct can_begin<T, std::void_t<decltype(std::declval<T>().begin())>> : std::true_type {};

static_assert(can_take_area<const TactileState&>::value);
static_assert(can_take_finger<const TactileState&>::value);
static_assert(can_begin<const TactileState&>::value);
static_assert(!can_take_area<TactileState&&>::value);
static_assert(!can_take_finger<TactileState&&>::value);
static_assert(!can_begin<TactileState&&>::value);

const HandDescription& gen2() { return get_description(HandModel::Gen2); }

// Gen2 without the baby finger's tactile, the palm cut to 32
const HandDescription& missing_baby()
{
  static const HandDescription description = [] {
    HandDescription out = get_description(HandModel::Gen2);
    out.taxel_count = 100;
    out.tactile_areas = {TactileArea::Thumb, TactileArea::Index, TactileArea::Middle, TactileArea::Ring,
                         TactileArea::Palm};
    out.tactile_area_sizes = {17, 17, 17, 17, 32};
    return out;
  }();
  return description;
}

HandSnapshot counting_snapshot()
{
  HandSnapshot snapshot{};
  for (std::size_t i = 0; i < kTaxelCapacity; ++i) snapshot.tactile.values[i] = static_cast<std::int32_t>(i);
  return snapshot;
}

void test_sized_by_description()
{
  const HandState s(gen2());
  check(s.actuators.position_count.size() == 16 && s.actuators.velocity_rpm.size() == 16 &&
            s.actuators.current_mA.size() == 16,
        "actuator arrays are 16");
  check(s.joints.position_rad.size() == 21 && s.joints.velocity_rad_s.size() == 21 && s.joints.effort_Nm.size() == 21,
        "joint arrays are 21");
  check(s.tactile.size() == 143, "tactile holds 143 taxels");
  check(s.commanded.target.empty() && s.commanded.target.capacity() >= 16, "target starts empty with room for 16");
  check(s.commanded.setpoint.size() == 16, "setpoint is 16");
}

void test_area_positions()
{
  HandState s;
  to_public(counting_snapshot(), gen2(), s);
  check(s.tactile[TactileArea::Thumb][0] == 0, "thumb taxel 0 at 0");
  check(s.tactile[TactileArea::Index][7] == 24, "index taxel 7 at 24");
  check(s.tactile[TactileArea::Baby][16] == 84, "baby taxel 16 at 84");
  check(s.tactile[TactileArea::Palm][0] == 85, "palm taxel 0 at 85");
  check(s.tactile[TactileArea::Palm][57] == 142, "palm taxel 57 at 142");
  check(s.tactile[TactileArea::Palm].size() == 58, "palm has 58");
  check(s.tactile[Finger::Index][7] == s.tactile[TactileArea::Index][7], "Finger and TactileArea pick the same slot");

  std::size_t visited = 0;
  bool in_order = true;
  for (std::int32_t v : s.tactile) {
    in_order = in_order && v == static_cast<std::int32_t>(visited);
    ++visited;
  }
  check(visited == 143 && in_order, "range-for visits every taxel once in order");
}

void test_out_of_range()
{
  HandState s(gen2());
  try {
    (void)s.tactile[TactileArea::Index][17];
    check(false, "index taxel 17 throws");
  } catch (const Exception& error) {
    check(error.code() == 110, "out of range is E110");
    check(ends_with(error.what(), "cannot read tactile: Index has 17 taxels, asked for 17"), "out of range message");
  }
}

void test_missing_area()
{
  HandState s;
  to_public(counting_snapshot(), missing_baby(), s);
  check(s.tactile.size() == 100, "the layout holds 100 taxels");
  check(s.tactile[TactileArea::Baby].size() == 0, "a missing area is empty");
  check(s.tactile[Finger::Baby].size() == 0, "a missing finger is empty");
  int runs = 0;
  for (std::int32_t v : s.tactile[TactileArea::Baby]) runs += v * 0 + 1;
  check(runs == 0, "range-for over a missing area runs 0 times");
  check(s.tactile[TactileArea::Palm].size() == 32 && s.tactile[TactileArea::Palm][0] == 68,
        "the palm follows the four fingers");
  try {
    (void)s.tactile[TactileArea::Baby][7];
    check(false, "a missing area throws on access");
  } catch (const Exception& error) {
    check(error.code() == 110 && ends_with(error.what(), "cannot read tactile: Baby has 0 taxels, asked for 7"),
          "missing area message");
  }
}

// A moved-from state reads every area empty and throws E110 on access
void test_moved_from()
{
  HandState from;
  to_public(counting_snapshot(), gen2(), from);
  const HandState to = std::move(from);
  check(to.tactile[TactileArea::Index][7] == 24, "the moved-to state keeps the values");

  const Taxels index = from.tactile[TactileArea::Index];
  check(index.size() == 0, "a moved-from area is empty, got " + std::to_string(index.size()));
  if (index.size() == 0) {
    try {
      (void)index[3];
      check(false, "a moved-from area throws on access");
    } catch (const Exception& error) {
      check(error.code() == 110, "a moved-from access is E110");
    }
  }
}

void test_commanded_length()
{
  HandSnapshot snapshot{};
  HandState s(gen2());
  snapshot.commanded.command_mode = CommandMode::JointPosition;
  to_public(snapshot, gen2(), s);
  check(s.commanded.target.size() == 16, "joint command target is active_joint_count");
  snapshot.commanded.command_mode = CommandMode::ActuatorEffort;
  to_public(snapshot, gen2(), s);
  check(s.commanded.target.size() == 16, "actuator command target is actuator_count");
  snapshot.commanded.command_mode = CommandMode::Idle;
  to_public(snapshot, gen2(), s);
  check(s.commanded.target.empty(), "Idle target is empty");
}

void test_reuse_storage()
{
  HandState s(gen2());
  const std::int32_t* position = s.actuators.position_count.data();
  const std::int32_t* tactile = s.tactile.begin();
  to_public(counting_snapshot(), gen2(), s);
  to_public(counting_snapshot(), gen2(), s);
  check(s.actuators.position_count.data() == position, "same-size reads keep the actuator storage");
  check(s.tactile.begin() == tactile, "same-size reads keep the tactile storage");
}

void test_diagnostics_sized()
{
  const Diagnostics empty(gen2());
  check(empty.actuator_health.size() == 16, "actuator_health is 16");
  check(empty.comms_health.receive_status.size() == 12, "receive_status follows receive_names");
  check(empty.comms_health.receive_interval_ms.size() == 12, "receive_interval_ms follows receive_names");
  check(empty.comms_health.transmit_status.size() == 1, "transmit_status follows transmit_names");
  check(empty.comms_health.transmit_interval_ms.size() == 1, "transmit_interval_ms follows transmit_names");
  check(empty.comms_health.receive_status[0] == CommsStatus::Inactive &&
            std::isnan(empty.comms_health.receive_interval_ms[0]),
        "a new Diagnostics reads Inactive with no interval");

  DiagnosticsSnapshot snapshot{};
  check(std::isnan(snapshot.comms_health.transmit_interval_ms[0]), "a new snapshot holds no interval");
  snapshot.comms_health.receive_status[11] = CommsStatus::Ok;
  snapshot.comms_health.receive_interval_ms[11] = 10.0F;
  snapshot.comms_health.transmit_status[0] = CommsStatus::Failed;
  Diagnostics diagnostics;
  to_public(snapshot, gen2(), diagnostics);
  check(diagnostics.comms_health.receive_interval_ms.size() == 12 &&
            diagnostics.comms_health.receive_status[11] == CommsStatus::Ok &&
            diagnostics.comms_health.receive_interval_ms[11] == 10.0F,
        "palm2 is the last receive entry");
  check(diagnostics.comms_health.transmit_status.size() == 1 &&
            diagnostics.comms_health.transmit_status[0] == CommsStatus::Failed,
        "command is the transmit entry");
}

}  // namespace

int main()
{
  test_sized_by_description();
  test_area_positions();
  test_out_of_range();
  test_missing_area();
  test_moved_from();
  test_commanded_length();
  test_reuse_storage();
  test_diagnostics_sized();
  if (g_failures == 0) {
    std::printf("sized_state_test: PASS\n");
  }
  return g_failures;
}
