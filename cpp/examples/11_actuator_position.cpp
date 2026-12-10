// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

// AIDIN Hand Gen2 SDK, ActuatorPositionCommand, the target that goes straight to the drives
//
// The command is one encoder count per actuator, sent as written: no filter, no inverse
// kinematics and no workspace clamp. This example sends the actuator position example from the
// user guide once and holds it until Ctrl-C.
//
// Run as: 11_actuator_position [left|right] [interface=can0] [hand_model=gen2|gen2b]
// Needs a real hand. home() drives every finger into its hard stop, and the hand then moves to
// the example counts.

#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstddef>
#include <cstdio>
#include <csignal>
#include <string>
#include <thread>

#include <aidin_hand2/aidin_hand2.hpp>

using namespace aidin_hand2;

namespace
{
// A signal only asks the loop to stop, so the HandManager destructor still runs.
std::atomic<bool> g_shutdown{false};

constexpr const char* kName = "[example11]";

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

  // One of the ring finger's actuators, which are 10, 11 and 12.
  constexpr std::size_t kActuator = 11;

  constexpr std::chrono::milliseconds kRefresh{100};

  try {
    HandConfig config{argc > 2 ? argv[2] : "can0", side, *hand_model};
    config.auto_home = false;

    HandManager manager;
    Hand hand = manager.create(config);
    const HandDescription& description = hand.get_description();
    hand.connect();

    // 1) Keep the cap low. It is the only limit on how hard an unreachable count is pushed.
    hand.set_max_effort(400.0);

    hand.run();
    hand.home();

    // 2) The example counts per model, the joint example pose through ik_joint_to_actuator().
    //    1000 is the lowest count the SDK sends to a drive.
    ActuatorPositionCommand pose(description);
    switch (*hand_model) {
      case HandModel::Gen2:
        pose.target = {
            257540, 1000,   1000,  167620,  // thumb   a0 a1 a2 a3
            1000,   21524,  1000,           // index   a1 a2 a3
            21524,  1000,   1000,           // middle
            219255, 219255, 146365,         // ring
            219255, 219255, 146365};        // baby
        break;
      case HandModel::Gen2B:
        pose.target = {
            257540, 1000,   1000,  167620,  // thumb   a0 a1 a2 a3
            1000,   21524,  1000,           // index   a1 a2 a3
            21524,  1000,   1000,           // middle
            219255, 219255, 146365,         // ring
            219255, 219255, 146365};        // baby
        break;
    }
    if (!hand.set_command(pose)) return 1;

    // 3) The command holds until Ctrl-C.
    HandState state(description);
    print_line("info", "holding the example counts, ctrl-c to finish");
    while (!g_shutdown.load()) {
      hand.get_state(state);
      print_live("a%zu asked %9.0f -> setpoint %9.0f, reached %9d cnt, %6d mA", kActuator,
                 pose.target[kActuator], state.commanded.setpoint[kActuator],
                 state.actuators.position_count[kActuator], state.actuators.current_mA[kActuator]);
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
