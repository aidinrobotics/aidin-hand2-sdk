// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

// AIDIN Hand Gen2 SDK, a program that runs once and gives up on the first failure
//
// logging -> create -> connect -> run (homes) -> grip and release five times -> exit
// One try around the whole thing: on a failure the program exits, someone fixes the cause, and
// it runs again
//
// Run as: 20_exit_on_failure [left|right] [interface=can0] [hand_model=gen2|gen2b]
// Needs a real hand. auto_home is on, so run() drives every finger into its hard stop:
// clear the space around the hand before running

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
constexpr const char* kName = "[example20]";

// Writes "[time] [name] [level] " in the layout of the SDK console log
void print_prefix(const char* level);
// One line in the layout of the SDK console log
void print_line(const char* level, const char* format, ...);

// A signal only asks the cycle loop to stop, so the HandManager destructor can close the link
std::atomic<bool> g_shutdown{false};
}  // namespace

int main(int argc, char** argv)
{
  for (const int signal_number : {SIGINT, SIGTERM, SIGHUP, SIGTSTP}) {
    std::signal(signal_number, [](int) { g_shutdown.store(true); });
  }

  set_log_level(LogLevel::Info);
  set_log_to_console(true);

  const HandSide side = (argc > 1 && std::string(argv[1]) == "right") ? HandSide::Right : HandSide::Left;
  const std::optional<HandModel> hand_model = parse_hand_model(argc > 3 ? argv[3] : "gen2");
  if (!hand_model) {
    print_line("error", "hand_model must be gen2 or gen2b, got %s", argv[3]);
    return 1;
  }

  // Declared before the try so its destructor also runs on a failure
  HandManager manager;
  int exit_code = 0;

  try {
    HandConfig config{argc > 2 ? argv[2] : "can0", side, *hand_model};
    config.auto_home = true;  // run() homes before it enables control

    Hand hand = manager.create(config);
    hand.connect();
    hand.set_max_effort(600.0);   // 0.1 % of rated current
    hand.run();                   // returns once homing is done and the drives are enabled

    JointPositionCommand open(hand.get_description());

    JointPositionCommand close(hand.get_description());
    close.target = {
        0.30, 0.50, 0.00, 0.40,   // thumb   j0 j1 [j2=abduction] j3
        0.00, 0.60, 0.50,         // index   [j1=abduction] j2 j3
        0.00, 0.60, 0.50,         // middle
        0.00, 0.60, 0.50,         // ring
        0.00, 0.60, 0.50};        // baby

    // A refused command is a failure as well
    const auto send = [&](const JointPositionCommand& pose) {
      if (hand.set_command(pose)) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
        return true;
      }
      print_line("error", "giving up after a refused command");
      exit_code = 1;
      return false;
    };
    for (int cycle = 0; cycle < 5 && !g_shutdown.load(); ++cycle) {
      print_line("info", "cycle %d/5", cycle + 1);
      if (!send(close) || !send(open)) break;
    }

    // Ctrl-C is not a failure, so the exit code stays 0
    if (g_shutdown.load()) print_line("info", "interrupted");
  } catch (const Exception& error) {
    print_line("error", "failed: %s", error.what());
    exit_code = 1;
  }

  flush_log();
  return exit_code;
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
}  // namespace
