// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

// AIDIN Hand Gen2 SDK, reading HandState and knowing what each field is worth
//
// get_state() copies one snapshot: the actuator measurements, the joint values derived from
// them, the tactile readings, and the command as applied this cycle. After homing, the hand
// holds the example pose until Ctrl-C, and the fields show on one live line.
//
// Run as: 14_read_state [left|right] [interface=can0] [hand_model=gen2|gen2b]
// Needs a real hand. home() drives every finger into its hard stop, and the fingers then move to
// the example pose, so clear the space around the hand.

#include <atomic>
#include <chrono>
#include <cmath>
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

constexpr const char* kName = "[example14]";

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

  // Index j1 as an active joint index, and one of the index finger's actuators.
  constexpr std::size_t kActive   = 4;
  constexpr std::size_t kActuator = 5;

  try {
    HandConfig config{argc > 2 ? argv[2] : "can0", side, *hand_model};
    config.auto_home = false;

    HandManager manager;
    Hand hand = manager.create(config);
    const HandDescription& description = hand.get_description();
    const std::size_t joint = description.active_joints[kActive];

    // 1) Before connect() no cycle has stamped the snapshot, so timestamp is 0.
    HandState state(description);
    hand.get_state(state);
    print_line("info", "before connect: timestamp %lld", static_cast<long long>(state.timestamp));

    hand.connect();
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    // 2) Connected applies no torque, so setpoint_mode is None and setpoint holds NaN.
    hand.get_state(state);
    print_line("info", "after connect: timestamp %lld ns since the epoch", static_cast<long long>(state.timestamp));
    print_line("info", "setpoint_mode %s, source %s", to_string(state.commanded.setpoint_mode),
               to_string(state.commanded.source));

    hand.set_max_effort(600.0);
    hand.run();
    hand.home();

    // 3) The example pose in active joint order. Index j1 lies outside the workspace, so the
    //    applied target in state.commanded differs from the one sent.
    JointPositionCommand pose(description);
    pose.target = {
        1.5708, 0.0,    0.0,    1.2217,  // thumb   j0 j1 j2 j3   90  0  0 70 deg
       -0.2618, 0.0,    0.0,             // index   j1 j2 j3     -15  0  0
        0.2618, 0.0,    0.0,             // middle                15  0  0
        0.0,    1.5708, 1.3963,          // ring                   0 90 80
        0.0,    1.5708, 1.3963};         // baby                   0 90 80
    if (!hand.set_command(pose)) return 1;

    // 4) Read the state and the diagnostics once per pass, and print from those two copies.
    Diagnostics diagnostics(description);
    print_line("info", "holding the example pose, ctrl-c to finish");
    while (!g_shutdown.load()) {
      hand.get_state(state);
      hand.get_diagnostics(diagnostics);

      // target is empty for an Idle echo, so its size is checked before indexing.
      const CommandedState& commanded = state.commanded;
      const double applied = commanded.target.size() > kActive ? commanded.target[kActive] : std::nan("");
      print_live("cycle %llu | index j1 sent %+.3f, applied %+.3f, measured %+.3f rad"
                 " | actuator %zu setpoint %6.0f, measured %6d cnt | %s",
                 static_cast<unsigned long long>(diagnostics.loop_health.cycles),
                 pose.target[kActive], applied, state.joints.position_rad[joint],
                 kActuator, commanded.setpoint[kActuator], state.actuators.position_count[kActuator],
                 to_string(commanded.source));
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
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
