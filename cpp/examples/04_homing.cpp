// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

// AIDIN Hand Gen2 SDK, homing and the encoder counts it sets up
//
// Homing gives the encoders their absolute reference, so it comes before any command. This
// example prints the counts before and after home(), then shows the lowest and highest count on
// one live line. No command is sent.
//
// Run as: 04_homing [left|right] [interface=can0] [hand_model=gen2|gen2b]
// Needs a real hand. home() drives every finger into its hard stop, so clear the space around
// the hand. Ctrl-C finishes.

#include <algorithm>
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
// A signal only asks the display loop to stop. Ctrl-C during homing takes effect once home()
// returns.
std::atomic<bool> g_shutdown{false};

constexpr const char* kName = "[example04]";

// Writes "[time] [name] [level] " in the layout of the SDK console log
void print_prefix(const char* level);
// One line in the layout of the SDK console log
void print_line(const char* level, const char* format, ...);
// The same line rewritten in place, for values that change while a pose is held
void print_live(const char* format, ...);

// Eight actuators to a row, each index above its count.
constexpr int kFieldWidth    = 7;
constexpr int kColumnsPerRow = 8;

void print_count_table(const HandDescription& description, const HandState& state);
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

  try {
    HandConfig config{argc > 2 ? argv[2] : "can0", side, *hand_model};
    config.auto_home = false;  // home() is called below

    HandManager manager;
    Hand hand = manager.create(config);
    const HandDescription& description = hand.get_description();
    hand.connect();

    // 1) Cap the current before anything moves. Homing pushes into the hard stops with this cap.
    hand.set_max_effort(600.0);  // % of rated current × 10, so 60 %

    Diagnostics diagnostics(description);
    hand.get_diagnostics(diagnostics);
    print_line("info", "homing_state %s", to_string(diagnostics.homing_state));

    // 2) The counts before homing, whatever the drives powered up with.
    HandState state(description);
    hand.get_state(state);
    print_line("info", "counts before homing, no reference yet");
    print_count_table(description, state);

    // 3) home() blocks until every finger has reached its hard stop. It enables the drives itself.
    hand.home();

    // 4) The counts right after homing read about 0, the hard stop itself.
    hand.get_state(state);
    print_line("info", "counts after homing, 0 is the hard stop");
    print_count_table(description, state);

    // 5) The lowest and highest count, which settle at about 1000, the hold off the hard stop.
    print_line("info", "lowest and highest over %zu actuators, ctrl-c to finish", description.actuator_count);
    while (!g_shutdown.load()) {
      hand.get_state(state);
      const auto [lowest, highest] = std::minmax_element(state.actuators.position_count.begin(),
                                                         state.actuators.position_count.end());
      print_live("lowest %7d cnt  highest %7d cnt", *lowest, *highest);
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    std::printf("\n");

    // 6) A clear_fault() from Faulted puts homing_state back to NotRun, so a recovered hand homes again.
    hand.stop();
    hand.get_diagnostics(diagnostics);
    print_line("info", "homing_state %s", to_string(diagnostics.homing_state));
  } catch (const Exception& error) {
    // E504 is homing itself failing, and the message names the actuators that missed their stop.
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

void print_count_table(const HandDescription& description, const HandState& state)
{
  for (std::size_t base = 0; base < description.actuator_count; base += kColumnsPerRow) {
    const std::size_t end = std::min(base + kColumnsPerRow, description.actuator_count);
    for (std::size_t a = base; a < end; ++a) {
      char index_label[8];
      std::snprintf(index_label, sizeof(index_label), "a%zu", a);
      std::printf("%*s", kFieldWidth, index_label);
    }
    std::putchar('\n');
    for (std::size_t a = base; a < end; ++a) {
      std::printf("%*d", kFieldWidth, state.actuators.position_count[a]);
    }
    std::putchar('\n');
  }
  std::fflush(stdout);
}
}  // namespace
