// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

// AIDIN Hand Gen2 SDK, a monitor that reads Diagnostics and prints it
//
// Connects and only reads, twice a second: the alert, the loop fields, any actuator issue or
// error code, and any frame or command that went lost. Pull the CAN cable while it runs and the
// lifecycle turns to Faulted with error_code 403, and the cycle counter stops.
//
// Run as: 16_diagnostics [left|right] [interface=can0] [hand_model=gen2|gen2b]
// Needs a real hand, and moves nothing. Ctrl-C finishes.

#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <csignal>
#include <string>
#include <thread>
#include <vector>

#include <aidin_hand2/aidin_hand2.hpp>

using namespace aidin_hand2;

namespace
{
// A signal only asks the display loop to stop, so the HandManager destructor still runs.
std::atomic<bool> g_shutdown{false};

constexpr const char* kName = "[example16]";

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

  try {
    HandConfig config{argc > 2 ? argv[2] : "can0", side, *hand_model};
    config.auto_home = false;  // this example never leaves Connected

    HandManager manager;
    Hand hand = manager.create(config);
    const HandDescription& description = hand.get_description();
    hand.connect();

    print_line("info", "monitoring, pull the CAN cable to see the fault, ctrl-c to finish");

    Diagnostics diagnostics(description);
    HandState   state(description);
    while (!g_shutdown.load()) {
      // 1) One read of each, so every field in a row comes from the same cycle.
      hand.get_diagnostics(diagnostics);
      hand.get_state(state);
      const LoopHealth& loop        = diagnostics.loop_health;

      // 2) The alert, the loop fields and the timestamp. error_code is 0 until the lifecycle
      //    turns to Faulted.
      print_live("%-12s alert %-5s error %3u %-10s | cycles %10llu  miss %8llu"
                 "  period %5.3f ms  compute %5.3f ms  ts %s",
                 to_string(diagnostics.lifecycle), to_string(diagnostics.alert),
                 static_cast<unsigned>(diagnostics.error_code),
                 to_string(diagnostics.homing_state),
                 static_cast<unsigned long long>(loop.cycles),
                 static_cast<unsigned long long>(loop.deadline_misses),
                 loop.period_ms, loop.compute_ms,
                 state.timestamp == 0 ? "unset" : "advancing");

      // 3) An actuator issue or error code, on its own line so it stays in the history.
      for (std::size_t a = 0; a < description.actuator_count; ++a) {
        const ActuatorHealth& health = diagnostics.actuator_health[a];
        if (health.issue != ActuatorIssue::None || health.actuator_error_code != ActuatorErrorCode::None) {
          std::printf("\nactuator %2zu: issue %s, error code %s, enabled = %s\n", a,
                      to_string(health.issue), to_string(health.actuator_error_code),
                      health.enabled ? "yes" : "no");
        }
      }

      // 4) Any frame lost for more than 100 ms and any command that failed, named from the description.
      const CommsHealth& comms = diagnostics.comms_health;
      std::string lost;
      for (std::size_t i = 0; i < description.receive_names.size(); ++i) {
        if (comms.receive_status[i] == CommsStatus::Lost) lost += " " + description.receive_names[i];
      }
      std::string failed;
      for (std::size_t i = 0; i < description.transmit_names.size(); ++i) {
        if (comms.transmit_status[i] == CommsStatus::Failed) failed += " " + description.transmit_names[i];
      }
      if (!lost.empty()) std::printf("\nlost:%s\n", lost.c_str());
      if (!failed.empty()) std::printf("\nfailed:%s\n", failed.c_str());

      std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
    std::printf("\n");
    print_line("info", "done");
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
