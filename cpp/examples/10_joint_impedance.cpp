// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

// AIDIN Hand Gen2 SDK, JointImpedanceCommand, joint angles through the joint impedance controller
//
// The command is 16 joint angles in rad, which the controller turns into an effort toward each
// target. This example sends the example pose once and holds it until Ctrl-C, showing one ring
// finger axis. The controller is still in development and its behaviour may change.
//
// Run as: 10_joint_impedance [left|right] [interface=can0] [hand_model=gen2|gen2b]
// Needs a real hand. home() drives every finger into its hard stop, and the fingers then move to
// the example pose. Press a finger to feel the force follow the displacement.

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

constexpr const char* kName = "[example10]";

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

  // Ring j2 as an active joint index, and one of the ring finger's three actuators.
  constexpr std::size_t kActive   = 11;
  constexpr std::size_t kActuator = 11;

  try {
    HandConfig config{argc > 2 ? argv[2] : "can0", side, *hand_model};
    config.auto_home = false;

    HandManager manager;
    Hand hand = manager.create(config);
    const HandDescription& description = hand.get_description();
    hand.connect();

    JointImpedanceConfig controller(description);
    controller.stiffness = {
        0.8, 0.8, 0.6, 0.8,   // thumb   j0 j1 j2 j3
        0.8, 0.6, 0.8,        // index   j1 j2 j3
        0.8, 0.6, 0.8,        // middle
        0.8, 0.6, 0.8,        // ring
        0.8, 0.6, 0.8};       // baby
    hand.set_controller_config(controller);
    hand.set_max_effort(500.0);

    hand.run();
    hand.home();

    // 1) The example pose in active joint order. Index and middle j1 lie outside the workspace,
    //    so the SDK clamps them.
    JointImpedanceCommand pose(description);
    pose.target = {
        1.5708, 0.0,    0.0,    1.2217,  // thumb   j0 j1 j2 j3   90  0  0 70 deg
       -0.2618, 0.0,    0.0,             // index   j1 j2 j3     -15  0  0
        0.2618, 0.0,    0.0,             // middle                15  0  0
        0.0,    1.5708, 1.3963,          // ring                   0 90 80
        0.0,    1.5708, 1.3963};         // baby                   0 90 80
    if (!hand.set_command(pose)) return 1;

    // 2) The command holds until Ctrl-C. The reached angle settles short of the target.
    const std::size_t joint = description.active_joints[kActive];
    HandState state(description);
    print_line("info", "holding the example pose, ctrl-c to finish");
    while (!g_shutdown.load()) {
      hand.get_state(state);
      print_live("ring j2 target %+.3f reached %+.3f rad  |  actuator %zu %6d mA",
                 pose.target[kActive], state.joints.position_rad[joint],
                 kActuator, state.actuators.current_mA[kActuator]);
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
