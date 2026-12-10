// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

// AIDIN Hand Gen2 SDK, a basic control example using only the public API
//
// create -> connect -> set_max_effort -> run -> home -> hold a pose until Ctrl-C -> stop -> destroy
// One header to include and one library to link. A failed call throws an Exception, and a
// refused set_*() call returns false and logs the reason
//
// Run as: basic_control [left|right] [interface=can0] [hand_model=gen2|gen2b]
// Needs a real hand, and the fingers move during home() and then to an example pose held until
// Ctrl-C

#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <csignal>
#include <string>
#include <thread>

#include <aidin_hand2/aidin_hand2.hpp>

using namespace aidin_hand2;

namespace
{
// A signal only asks the loop to stop, so stop() and destroy() below still run
std::atomic<bool> g_shutdown{false};

constexpr const char* kName = "[basic]";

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
  HandConfig config{argc > 2 ? argv[2] : "can0", side, *hand_model};

  constexpr std::chrono::milliseconds kRefresh{100};

  try {
    // 1) HandManager owns the resources and hands back a non-owning Hand
    HandManager manager;
    Hand hand = manager.create(config);
    hand.connect();

    // 2) Effort limit, 0.1 % of rated current
    hand.set_max_effort(1000.0);

    // 3) Enable the drives, then home
    hand.run();
    hand.home();

    // 4) A pose in active joint order, held until Ctrl-C
    const HandDescription& description = hand.get_description();
    JointPositionCommand pose(description);
    pose.target = {
        1.5708, 0.0,    0.0,    1.2217,  // thumb   j0 j1 j2 j3   90  0  0 70 deg
       -0.2618, 0.0,    0.0,             // index   j1 j2 j3     -15  0  0
        0.2618, 0.0,    0.0,             // middle                15  0  0
        0.0,    1.5708, 1.3963,          // ring                   0 90 80
        0.0,    1.5708, 1.3963};         // baby                   0 90 80
    if (!hand.set_command(pose)) {
      flush_log();
      return 1;
    }

    // 5) Print one actuator as it follows
    HandState state(description);
    print_line("info", "holding the example pose, ctrl-c to finish");
    while (!g_shutdown.load()) {
      hand.get_state(state);
      print_live("actuator 11 %7d cnt, %5d mA", state.actuators.position_count[11], state.actuators.current_mA[11]);
      std::this_thread::sleep_for(kRefresh);
    }
    std::printf("\n");

    // 6) Read the diagnostics, stop the motion, then end the session
    Diagnostics diagnostics(description);
    hand.get_diagnostics(diagnostics);
    unsigned actuator_errors = 0;
    for (const ActuatorHealth& health : diagnostics.actuator_health)
      if (health.actuator_error_code != ActuatorErrorCode::None) ++actuator_errors;
    print_line("info", "diagnostics: alert %s, lifecycle %s, actuator errors %u, cycles %llu, misses %llu, period %.3f ms",
               to_string(diagnostics.alert), to_string(diagnostics.lifecycle), actuator_errors,
               static_cast<unsigned long long>(diagnostics.loop_health.cycles),
               static_cast<unsigned long long>(diagnostics.loop_health.deadline_misses),
               diagnostics.loop_health.period_ms);

    // hand.run() turns control back on
    hand.stop();

    manager.destroy(hand);

    return 0;
  } catch (const Exception& error) {
    print_line("error", "%s", error.what());
    flush_log();
    return 1;
  }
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
