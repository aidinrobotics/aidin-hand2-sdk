// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

// AIDIN Hand Gen2 SDK, two hands under one HandManager
//
// One manager owns two hands, each with its own loop on its own CAN interface. Both cycle
// counters are shown on one line, and they drift apart because the loops run independently.
// destroy_all() then releases both.
//
// Run as: 02_two_hands [left_interface=can0] [right_interface=can1] [hand_model=gen2|gen2b]
// Needs two hands, one per interface. Nothing moves. Ctrl-C finishes.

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
// A signal only asks the poll loop to stop, so destroy_all() below still closes both links.
std::atomic<bool> g_shutdown{false};

constexpr const char* kName = "[example02]";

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

  const std::string left_interface  = argc > 1 ? argv[1] : "can0";
  const std::string right_interface = argc > 2 ? argv[2] : "can1";
  const std::optional<HandModel> parsed = parse_hand_model(argc > 3 ? argv[3] : "gen2");
  if (!parsed) {
    print_line("error", "hand_model must be gen2 or gen2b, got %s", argv[3]);
    return 1;
  }
  const HandModel hand_model = *parsed;

  try {
    // 1) Two configs that differ in interface and side. The side sets which CAN IDs to expect.
    HandConfig left_config{left_interface, HandSide::Left, hand_model};
    left_config.auto_home = false;  // nothing here asks for control

    HandConfig right_config{right_interface, HandSide::Right, hand_model};
    right_config.auto_home = false;

    // 2) One manager, two hands. Nothing is shared between them.
    HandManager manager;
    Hand left  = manager.create(left_config);
    Hand right = manager.create(right_config);

    // 3) Each connect() starts that hand's own loop.
    left.connect();
    right.connect();
    print_line("info", "ctrl-c to finish");

    // 4) Poll until Ctrl-C. Each hand answers from its own buffers.
    HandState   left_state(left.get_description());
    HandState   right_state(right.get_description());
    Diagnostics left_diagnostics(left.get_description());
    Diagnostics right_diagnostics(right.get_description());
    while (!g_shutdown.load()) {
      left.get_diagnostics(left_diagnostics);
      right.get_diagnostics(right_diagnostics);
      left.get_state(left_state);
      right.get_state(right_state);

      print_live("left %s cycles %llu  |  right %s cycles %llu  |  thumb a0 %d / %d cnt",
                 to_string(left_diagnostics.lifecycle),
                 static_cast<unsigned long long>(left_diagnostics.loop_health.cycles),
                 to_string(right_diagnostics.lifecycle),
                 static_cast<unsigned long long>(right_diagnostics.loop_health.cycles),
                 left_state.actuators.position_count[0],
                 right_state.actuators.position_count[0]);
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    std::printf("\n");

    // 5) A fault on one hand leaves the other running, so read both lifecycles.
    print_line("info", "left %s, right %s", to_string(left.get_lifecycle()), to_string(right.get_lifecycle()));

    // 6) destroy_all() stops each hand and closes both links.
    manager.destroy_all();
  } catch (const Exception& error) {
    // The [left] or [right] at the front of the message tells the two hands apart.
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
