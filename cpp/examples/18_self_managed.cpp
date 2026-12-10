// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

// AIDIN Hand Gen2 SDK, a loop that keeps the lifecycle in Running on its own
//
// create -> loop { read the lifecycle -> fill in the missing step -> send the next waypoint }
// The first cycle connects from Disconnected. A failure is tried again on the next cycle only
// when can_reconnect() allows it; any other failure ends the program
//
// Run as: 18_self_managed [left|right] [interface=can0] [hand_model=gen2|gen2b]
// Needs a real hand. auto_home is on, so the first run() drives every finger into its hard stop:
// clear the space around the hand before running

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <string>
#include <thread>
#include <vector>

#include <aidin_hand2/aidin_hand2.hpp>

using namespace aidin_hand2;

namespace
{
constexpr const char* kName = "[example18]";

// Writes "[time] [name] [level] " in the layout of the SDK console log
void print_prefix(const char* level);
// One line in the layout of the SDK console log
void print_line(const char* level, const char* format, ...);

// Paste a trajectory exported from the GUI sequence tab here. The abduction joints
// (thumb j2 and the j1 of every other finger) stay at 0
struct Waypoint {
  std::vector<double> target;   // rad
  int hold_ms;
};

const std::vector<Waypoint> kSequence = {
    {{0.00, 0.00, 0.00, 0.00,   // thumb   j0 j1 j2 j3
      0.00, 0.00, 0.00,         // index   j1 j2 j3
      0.00, 0.00, 0.00,         // middle
      0.00, 0.00, 0.00,         // ring
      0.00, 0.00, 0.00},        // baby
     1000},
    {{0.15, 0.25, 0.00, 0.20,
      0.00, 0.30, 0.25,
      0.00, 0.30, 0.25,
      0.00, 0.30, 0.25,
      0.00, 0.30, 0.25},
     800},
    {{0.30, 0.50, 0.00, 0.40,
      0.00, 0.60, 0.50,
      0.00, 0.60, 0.50,
      0.00, 0.60, 0.50,
      0.00, 0.60, 0.50},
     1200},
    {{0.15, 0.25, 0.00, 0.20,
      0.00, 0.30, 0.25,
      0.00, 0.30, 0.25,
      0.00, 0.30, 0.25,
      0.00, 0.30, 0.25},
     800},
};

std::atomic<bool> g_shutdown{false};

// Fills command with the waypoint the elapsed time falls into, wrapping back to the first one
void fill_next_command(JointPositionCommand& command);
// 50 Hz on an absolute deadline, so a slow cycle does not push every later one
void wait_next_period();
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
    config.auto_home = true;  // run() homes before it enables control, again after a cleared fault

    // The destructor confirms the stop and closes the link on the way out
    HandManager manager;
    Hand hand = manager.create(config);
    hand.set_max_effort(600.0);          // 0.1 % of rated current, independent of the lifecycle

    // Made once at the hand's size, then refilled every cycle
    JointPositionCommand command(hand.get_description());

    // Read when set_command() is refused, for the number of the fault
    Diagnostics diagnostics(hand.get_description());

    // The last failure printed, so one that repeats every cycle prints once
    std::string last_error;

    // Set once a failure has been judged worth another try, so a Faulted hand is cleared only
    // after its cause was seen
    bool retry_allowed = false;

    // False when the failure would repeat on every cycle and a person has to look
    const auto worth_retrying = [&](std::uint16_t code, const std::string& text) {
      if (!can_reconnect(code)) {
        print_line("error", "failed: %s", text.c_str());
        return false;
      }
      retry_allowed = true;
      if (last_error != text) print_line("warn", "%s, trying again", text.c_str());
      last_error = text;
      return true;
    };

    while (!g_shutdown.load()) {
      try {
        switch (hand.get_lifecycle()) {
          case HandLifecycle::Faulted:
            if (!retry_allowed) break;
            hand.clear_fault();
            hand.run();
            break;
          case HandLifecycle::Disconnected: hand.connect(); [[fallthrough]];
          case HandLifecycle::Connected:    hand.run();     break;
          case HandLifecycle::Running:      break;
        }
        fill_next_command(command);
        if (hand.set_command(command)) {
          retry_allowed = false;
          last_error.clear();
        } else {
          hand.get_diagnostics(diagnostics);
          const std::string text = "fault E" + std::to_string(diagnostics.error_code);
          if (!worth_retrying(diagnostics.error_code, text)) return 1;
        }
      } catch (const Exception& error) {
        if (!worth_retrying(error.code(), error.what())) return 1;
      }
      wait_next_period();
    }
  } catch (const Exception& error) {
    // Never started. The config was rejected, or the hand could not be created
    print_line("error", "failed: %s", error.what());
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

void fill_next_command(JointPositionCommand& command)
{
  static const auto start = std::chrono::steady_clock::now();

  int total_ms = 0;
  for (const Waypoint& waypoint : kSequence) total_ms += waypoint.hold_ms;

  const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                           std::chrono::steady_clock::now() - start)
                           .count();

  int offset_ms = static_cast<int>(elapsed % total_ms);
  for (const Waypoint& waypoint : kSequence) {
    if (offset_ms < waypoint.hold_ms) {
      command.target = waypoint.target;
      return;
    }
    offset_ms -= waypoint.hold_ms;
  }
  command.target = kSequence.back().target;
}

void wait_next_period()
{
  static auto next = std::chrono::steady_clock::now();
  next += std::chrono::milliseconds(20);
  std::this_thread::sleep_until(next);
}
}  // namespace
