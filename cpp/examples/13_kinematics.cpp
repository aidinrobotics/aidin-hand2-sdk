// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

// AIDIN Hand Gen2 SDK, converting between joint angles and encoder counts
//
// The first half converts a pose to counts and back with the free functions, which need no
// hand. The second half connects, if a hand is there, and shows on one live line that
// HandState::joints.position_rad is fk_actuator_to_joint() applied to the encoder counts.
//
// Run as: 13_kinematics [left|right] [interface=can0] [hand_model=gen2|gen2b]
// Runs without a hand, and nothing moves either way. With a hand attached, Ctrl-C finishes.

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstddef>
#include <cstdio>
#include <csignal>
#include <string>
#include <thread>
#include <vector>

#include <aidin_hand2/aidin_hand2.hpp>

using namespace aidin_hand2;

namespace
{
// A signal only asks the display loop to stop, so the HandManager destructor still runs.
std::atomic<bool> g_shutdown{false};

constexpr const char* kName = "[example13]";

// Writes "[time] [name] [level] " in the layout of the SDK console log
void print_prefix(const char* level);
// One line in the layout of the SDK console log
void print_line(const char* level, const char* format, ...);
// The same line rewritten in place, for values that change while a pose is held
void print_live(const char* format, ...);
}  // namespace

int main(int argc, char** argv)
{
  for (const int signal_number : {SIGINT, SIGTERM, SIGHUP, SIGTSTP}) {
    std::signal(signal_number, [](int) { g_shutdown.store(true); });
  }

  const HandSide side = (argc > 1 && std::string(argv[1]) == "right") ? HandSide::Right : HandSide::Left;
  const std::optional<HandModel> parsed = parse_hand_model(argc > 3 ? argv[3] : "gen2");
  if (!parsed) {
    print_line("error", "hand_model must be gen2 or gen2b, got %s", argv[3]);
    return 1;
  }
  const HandModel hand_model = *parsed;
  // The model's description gives the counts and the index order, and needs no hand.
  const HandDescription& description = get_description(hand_model);

  // 1) A pose in joint space, the same 16 active joints a command carries. Index and middle j1
  //    lie outside the workspace, so clamp() moves the pose inside it as set_command() would.
  JointPositionCommand command(description);
  command.target = {
      1.5708, 0.0,    0.0,    1.2217,  // thumb   j0 j1 j2 j3   90  0  0 70 deg
     -0.2618, 0.0,    0.0,             // index   j1 j2 j3     -15  0  0
      0.2618, 0.0,    0.0,             // middle                15  0  0
      0.0,    1.5708, 1.3963,          // ring                   0 90 80
      0.0,    1.5708, 1.3963};         // baby                   0 90 80
  command.clamp(description);
  const std::vector<double>& pose = command.target;

  // 2) Joint angles to encoder counts, one integer count per actuator.
  std::vector<int> encoder(description.actuator_count);
  ik_joint_to_actuator(hand_model, pose, encoder);

  print_line("info", "ik_joint_to_actuator, %zu active joints in, %zu counts out", pose.size(), encoder.size());
  for (std::size_t a = 0; a < description.actuator_count; ++a) {
    const bool line_end = a == 3 || a == 6 || a == 9 || a == 12 || a + 1 == description.actuator_count;
    std::printf("a%-2zu %7d%s", a, encoder[a], line_end ? "\n" : "  ");
  }

  // 3) Back to joint angles. This fills every joint, the passive one of each digit included.
  std::vector<double> joints(description.joint_count);
  fk_actuator_to_joint(hand_model, encoder, joints);

  print_line("info", "fk_actuator_to_joint, %zu counts in, %zu angles out in rad", encoder.size(), joints.size());
  for (std::size_t j = 0; j < description.joint_count; ++j) {
    const bool line_end = j % 5 == 4 || j + 1 == description.joint_count;
    std::printf("j%-2zu %+.4f%s", j, joints[j], line_end ? "\n" : "  ");
  }

  // 4) active_joints holds the joint index of each active joint.
  const std::vector<std::size_t>& active_joints = description.active_joints;

  // 5) The round trip. The rounding to integer counts bounds the deviation.
  double worst = 0.0;
  for (std::size_t j = 0; j < description.active_joint_count; ++j) {
    worst = std::fmax(worst, std::fabs(joints[active_joints[j]] - pose[j]));
  }
  print_line("info", "round trip through active_joints, worst deviation %.2e rad", worst);

  // 6) The passive angles, output only.
  std::string passive;
  for (const std::size_t j : description.passive_joints) {
    char entry[32];
    std::snprintf(entry, sizeof(entry), "  j%zu %+.4f", j, joints[j]);
    passive += entry;
  }
  print_line("info", "passive joints:%s", passive.c_str());

  // 7) The same conversion inside the SDK, if a hand is there to connect to.
  if (g_shutdown.load()) return 0;

  try {
    HandConfig config{argc > 2 ? argv[2] : "can0", side, hand_model};
    config.auto_home = false;

    HandManager manager;
    Hand hand = manager.create(config);
    hand.connect();

    print_line("info", "sdk joints against the same call made here, ctrl-c to finish");

    // 8) The SDK fills state.joints from the same counts, so the two columns agree.
    constexpr std::size_t kJoint = 6;  // the index finger's active joint 5
    HandState state(hand.get_description());
    std::vector<double> computed(description.joint_count);
    while (!g_shutdown.load()) {
      hand.get_state(state);
      fk_actuator_to_joint(hand_model, state.actuators.position_count, computed);

      double diff = 0.0;
      for (std::size_t j = 0; j < description.joint_count; ++j) {
        diff = std::fmax(diff, std::fabs(computed[j] - state.joints.position_rad[j]));
      }
      print_live("j%zu state %+.6f, computed %+.6f rad, worst over %zu joints %.2e rad",
                 kJoint, state.joints.position_rad[kJoint], computed[kJoint], description.joint_count, diff);
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    std::printf("\n");
    print_line("info", "done");
  } catch (const Exception& error) {
    // No hand attached is the ordinary case here, so it is not a failure.
    print_line("warn", "no hand to compare against: %s", error.what());
    print_line("info", "the conversion half above needed no connection");
  }

  return 0;
}

namespace
{
void print_prefix(const char* level)
{
  const long long ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                           std::chrono::system_clock::now().time_since_epoch())
                           .count();
  char level_field[16];
  std::snprintf(level_field, sizeof(level_field), "[%s]", level);
  std::printf("[%lld.%09lld] %-13s %-10s ", ns / 1000000000, ns % 1000000000, kName, level_field);
}

void print_line(const char* level, const char* format, ...)
{
  print_prefix(level);
  va_list args;
  va_start(args, format);
  std::vprintf(format, args);
  va_end(args);
  std::printf("\n");
  std::fflush(stdout);
}

void print_live(const char* format, ...)
{
  std::printf("\r\033[K");
  print_prefix("info");
  va_list args;
  va_start(args, format);
  std::vprintf(format, args);
  va_end(args);
  std::fflush(stdout);
}
}  // namespace
