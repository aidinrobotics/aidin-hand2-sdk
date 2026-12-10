// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

// AIDIN Hand Gen2 SDK, who owns the hand and what a Hand handle actually is
//
// HandManager owns the resources and Hand is a handle that points at them. This example
// creates a hand, connects it, and shows the lifecycle and the loop cycle counter on one line.
// Then it calls destroy() and exits.
//
// Run as: 01_create_and_destroy [left|right] [interface=can0] [hand_model=gen2|gen2b]
// Needs a real hand on the interface. Nothing moves. Ctrl-C finishes.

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
// A signal only asks the display loop to stop, so destroy() below still closes the link.
std::atomic<bool> g_shutdown{false};

constexpr const char* kName = "[example01]";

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

  // 1) The constructor rejects an empty interface name, or a side or hand model outside its enum.
  HandConfig config{argc > 2 ? argv[2] : "can0", side, *hand_model};
  config.auto_home = false;  // nothing here asks for control, so homing never comes up

  try {
    // 2) The manager owns the hand. It is move-only, so there is exactly one owner.
    HandManager manager;

    Hand hand = manager.create(config);
    print_line("info", "hand created, lifecycle %s", to_string(hand.get_lifecycle()));

    // 3) connect() starts the control and communication loop. The drives stay off.
    hand.connect();
    print_line("info", "ctrl-c to finish");

    // 4) The loop runs on its own thread, so the cycle counter advances between reads.
    Diagnostics diagnostics(hand.get_description());
    while (!g_shutdown.load()) {
      hand.get_diagnostics(diagnostics);
      print_live("lifecycle %-12s cycles %10llu  period %5.3f ms",
                 to_string(diagnostics.lifecycle),
                 static_cast<unsigned long long>(diagnostics.loop_health.cycles),
                 diagnostics.loop_health.period_ms);
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    std::printf("\n");

    // 5) destroy() closes the link and releases what this handle points at.
    manager.destroy(hand);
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
