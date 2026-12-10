// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

// AIDIN Hand Gen2 SDK, JointPositionCommand
//
// The command is 16 joint angles in rad, one per active joint. This example sends the example pose
// once and holds it until Ctrl-C, showing how two of the joints follow.
//
// Run as: 09_joint_position [left|right] [interface=can0] [hand_model=gen2|gen2b]
// Needs a real hand. home() drives every finger into its hard stop, and the fingers then move to
// the example pose, so clear the space around the hand.

#include <atomic>
#include <chrono>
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
// A signal only asks the loop to stop, so the HandManager destructor still stops the hand.
std::atomic<bool> g_shutdown{false};

constexpr const char* kName = "[example09]";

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
  const std::optional<HandModel> hand_model = parse_hand_model(argc > 3 ? argv[3] : "gen2");
  if (!hand_model) {
    print_line("error", "hand_model must be gen2 or gen2b, got %s", argv[3]);
    return 1;
  }

  constexpr std::chrono::milliseconds kRefresh{100};

  try {
    HandConfig config{argc > 2 ? argv[2] : "can0", side, *hand_model};
    config.auto_home = false;

    HandManager manager;
    Hand hand = manager.create(config);
    const HandDescription& description = hand.get_description();
    hand.connect();

    JointPositionConfig controller;
    controller.filter_enabled = true;
    controller.cutoff_freq    = 10.0;      // Hz
    controller.deadband       = 0.000873;  // rad
    hand.set_controller_config(controller);
    hand.set_max_effort(600.0);

    hand.run();
    hand.home();

    // 1) The example pose in active joint order, the thumb's four first, then three per long finger.
    //    Index and middle j1 lie outside the workspace, so the SDK clamps them.
    JointPositionCommand pose(description);
    pose.target = {
        1.5708, 0.0,    0.0,    1.2217,  // thumb   j0 j1 j2 j3   90  0  0 70 deg
       -0.2618, 0.0,    0.0,             // index   j1 j2 j3     -15  0  0
        0.2618, 0.0,    0.0,             // middle                15  0  0
        0.0,    1.5708, 1.3963,          // ring                   0 90 80
        0.0,    1.5708, 1.3963};         // baby                   0 90 80
    if (!hand.set_command(pose)) return 1;

    // 2) The command holds until Ctrl-C. reached is the angle the SDK computes from the encoders.
    const std::vector<std::size_t>& active_joints = description.active_joints;
    HandState state(description);
    print_line("info", "holding the example pose, ctrl-c to finish");
    while (!g_shutdown.load()) {
      hand.get_state(state);
      print_live("thumb j0 asked %+.3f reached %+.3f  |  ring j2 asked %+.3f reached %+.3f rad",
                 pose.target[0], state.joints.position_rad[active_joints[0]],
                 pose.target[11], state.joints.position_rad[active_joints[11]]);
      std::this_thread::sleep_for(kRefresh);
    }
    std::printf("\n");

    hand.stop();
  } catch (const Exception& error) {
    print_line("error", "%s", error.what());
    return 1;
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
