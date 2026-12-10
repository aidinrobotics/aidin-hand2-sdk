// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

// AIDIN Hand Gen2 SDK, the current cap and what it does to a blocked finger
//
// set_max_effort() caps the drive current in units of 0.1 % of the rated 400 mA. This example sets
// one cap for every actuator, then a cap per actuator, and holds the example pose until Ctrl-C.
// Hold a finger and the measured current climbs up to the cap.
//
// Run as: 05_max_effort [left|right] [interface=can0] [hand_model=gen2|gen2b]
// Needs a real hand. home() drives every finger into its hard stop, and the fingers then move
// against whatever is in the way, including your hand.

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

constexpr const char* kName = "[example05]";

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

  // A cap of 1000 is 100 % of this, so cap * kRatedCurrent_mA / 1000 is the cap in mA.
  constexpr double kRatedCurrent_mA = 400.0;

  try {
    HandConfig config{argc > 2 ? argv[2] : "can0", side, *hand_model};
    config.auto_home = false;

    HandManager manager;
    Hand hand = manager.create(config);
    const HandDescription& description = hand.get_description();
    hand.connect();

    // 1) One cap for every actuator, set before run() so the first command is already capped.
    //    get_max_effort() reads the applied value back.
    hand.set_max_effort(300.0);
    print_line("info", "cap 300, get_max_effort()[0] %.0f", hand.get_max_effort()[0]);

    hand.run();
    hand.home();

    // 2) A cap per actuator that keeps the thumb higher.
    hand.set_max_effort({
        1000, 1000, 1000, 1000,   // thumb   a0 a1 a2 a3
         800,  800,  800,         // index   a1 a2 a3
         800,  800,  800,         // middle
         800,  800,  800,         // ring
         800,  800,  800});       // baby
    const std::vector<double> cap = hand.get_max_effort();

    // 3) The example pose in active joint order. Index and middle j1 lie outside the workspace,
    //    so the SDK clamps them.
    JointPositionCommand pose(description);
    pose.target = {
        1.5708, 0.0,    0.0,    1.2217,  // thumb   j0 j1 j2 j3   90  0  0 70 deg
       -0.2618, 0.0,    0.0,             // index   j1 j2 j3     -15  0  0
        0.2618, 0.0,    0.0,             // middle                15  0  0
        0.0,    1.5708, 1.3963,          // ring                   0 90 80
        0.0,    1.5708, 1.3963};         // baby                   0 90 80
    if (!hand.set_command(pose)) return 1;

    // 4) The command holds until Ctrl-C. Hold a finger to see its current reach the cap.
    HandState state(description);
    print_line("info", "holding the example pose, hold a finger to feel the cap, ctrl-c to finish");
    while (!g_shutdown.load()) {
      hand.get_state(state);
      print_live("measured / cap mA  a0 %5d / %3.0f  a4 %5d / %3.0f  a11 %5d / %3.0f",
                 state.actuators.current_mA[0], cap[0] * kRatedCurrent_mA / 1000.0,
                 state.actuators.current_mA[4], cap[4] * kRatedCurrent_mA / 1000.0,
                 state.actuators.current_mA[11], cap[11] * kRatedCurrent_mA / 1000.0);
      std::this_thread::sleep_for(kRefresh);
    }
    std::printf("\n");

    // 5) The cap is reissued whenever the link opens, so connect() and clear_fault() keep it.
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
