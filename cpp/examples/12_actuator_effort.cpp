// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

// AIDIN Hand Gen2 SDK, ActuatorEffortCommand, torque with no position in it at all
//
// The target is one current per actuator in 0.1 % of rated, and the sign is the direction.
// This example sends 300 on every actuator once and holds it until Ctrl-C. The fingers flex
// until something stops them.
//
// Run as: 12_actuator_effort [left|right] [interface=can0] [hand_model=gen2|gen2b]
// Needs a real hand. home() drives every finger into its hard stop, and every finger then
// flexes. Keep the cap low, as it is here.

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

constexpr const char* kName = "[example12]";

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

  // One of the index finger's actuators, which are 4, 5 and 6.
  constexpr std::size_t kActuator = 5;

  constexpr std::chrono::milliseconds kRefresh{100};

  try {
    HandConfig config{argc > 2 ? argv[2] : "can0", side, *hand_model};
    config.auto_home = false;

    HandManager manager;
    Hand hand = manager.create(config);
    const HandDescription& description = hand.get_description();
    hand.connect();

    // 1) Set a low cap first. It decides how hard the fingers press on what stops them.
    hand.set_max_effort(400.0);

    hand.run();
    hand.home();

    // 2) An entry for every actuator. The sign is the direction.
    ActuatorEffortCommand flex(description);
    flex.target = {
        300, 300, 300, 300,   // thumb   a0 a1 a2 a3
        300, 300, 300,        // index   a1 a2 a3
        300, 300, 300,        // middle
        300, 300, 300,        // ring
        300, 300, 300};       // baby
    if (!hand.set_command(flex)) return 1;

    // 3) The command holds until Ctrl-C. The setpoint is in 0.1 % of rated, the current in mA.
    HandState state(description);
    print_line("info", "holding 300 on every actuator, ctrl-c to finish");
    while (!g_shutdown.load()) {
      hand.get_state(state);
      print_live("a%zu asked %+7.1f -> setpoint %+7.1f, %8d cnt, %+7d rpm, %+7d mA", kActuator,
                 flex.target[kActuator], state.commanded.setpoint[kActuator],
                 state.actuators.position_count[kActuator], state.actuators.velocity_rpm[kActuator],
                 state.actuators.current_mA[kActuator]);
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
