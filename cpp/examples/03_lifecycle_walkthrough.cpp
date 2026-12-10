// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

// AIDIN Hand Gen2 SDK, calling the lifecycle by hand to see which calls the state accepts
//
// Pick a call by number from any of the four states and see whether it is taken or refused.
// The keys and the live state stay pinned to the bottom of the terminal, and the SDK log and
// each refusal print above them. Pull the CAN cable to watch the hand turn Faulted on its own.
//
// Run as: 03_lifecycle_walkthrough [left|right] [interface=can0] [hand_model=gen2|gen2b]
// Needs a real hand. home() drives every finger into its hard stop, and keys 8 and 9 move the
// fingers. Key 0 or Ctrl-C ends.

#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstddef>
#include <cstdio>
#include <csignal>
#include <mutex>
#include <string>
#include <vector>

#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <aidin_hand2/aidin_hand2.hpp>

using namespace aidin_hand2;

namespace
{
// A signal only asks the loop below to stop, so the HandManager destructor still stops the hand.
std::atomic<bool> g_shutdown{false};

constexpr const char* kName = "[example03]";

// Writes "[time] [name] [level] " in the layout of the SDK console log
void print_prefix(const char* level);
// One line in the layout of the SDK console log
void print_line(const char* level, const char* format, ...);

// ---------------------------------- Terminal ---------------------------------

// Single keypresses without Enter or echo, restored on the way out. Piped stdin is left alone.
class RawKeys
{
public:
  RawKeys() : restore_(::isatty(STDIN_FILENO) == 1)
  {
    if (!restore_) return;
    ::tcgetattr(STDIN_FILENO, &saved_);
    termios raw = saved_;
    raw.c_lflag &= ~(static_cast<tcflag_t>(ICANON) | static_cast<tcflag_t>(ECHO));
    raw.c_cc[VMIN]  = 0;
    raw.c_cc[VTIME] = 0;
    ::tcsetattr(STDIN_FILENO, TCSANOW, &raw);
    std::printf("\033[?25l");  // hide the cursor
  }

  ~RawKeys()
  {
    if (!restore_) return;
    std::printf("\033[?25h");
    std::fflush(stdout);
    ::tcsetattr(STDIN_FILENO, TCSANOW, &saved_);
  }

  RawKeys(const RawKeys&)            = delete;
  RawKeys& operator=(const RawKeys&) = delete;

private:
  bool    restore_;
  termios saved_{};
};

// ----------------------------------- Logging ---------------------------------

// SDK log lines arrive through set_log_callback(). They are queued while the block is up and
// printed straight away while a call is running, so a long call such as home() is seen live.
std::mutex               g_log_mutex;
std::vector<std::string> g_log_lines;
std::atomic<bool>        g_log_direct{false};

// Caps the queue for a hand that logs faster than the loop below drains.
constexpr std::size_t kMaxQueuedLogs = 200;

// Called on whichever thread logged, so the work here is one string and one short lock.
// The line carries the record's logger, which keeps it apart from the example's own lines.
void queue_log_line(const LogRecord& record);

// Direct printing is on for exactly as long as a call is running.
class DirectLogs
{
public:
  DirectLogs() { g_log_direct.store(true); }
  ~DirectLogs() { g_log_direct.store(false); }

  DirectLogs(const DirectLogs&)            = delete;
  DirectLogs& operator=(const DirectLogs&) = delete;
};

// --------------------------------- Status block -------------------------------

// The number of lines draw_status() prints, so the redraw can rewind over them.
constexpr int kStatusLines = 7;

constexpr const char* kRule = "───────────────────────────────────────────────────";

constexpr const char* kDim   = "\033[90m";
constexpr const char* kBold  = "\033[1m";
constexpr const char* kReset = "\033[0m";

// A colour per lifecycle state: green while running, red once faulted.
const char* color_of(HandLifecycle lifecycle);
const char* color_of(HomingState state);
// Rewinds over the block and clears from there down.
void erase_status(bool& drawn);
// Redraws the block in place, clearing each line before it is rewritten.
void draw_status(const Diagnostics& diagnostics, bool& drawn);
// Takes the block down and prints whatever the SDK logged since the last pass.
void flush_queued_logs(bool& drawn);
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
    // The SDK log goes through the callback instead of the console, so it cannot write through
    // the block. The callback gets Debug and up, so Info and up is kept here.
    set_log_to_console(false);
    set_log_callback([](const LogRecord& record) {
      if (record.level >= LogLevel::Info) queue_log_line(record);
    });

    HandConfig config{argc > 2 ? argv[2] : "can0", side, *hand_model};
    config.auto_home = false;  // home() is on the menu

    HandManager manager;
    Hand hand = manager.create(config);

    // Key 8 curls the long fingers to 1.0 rad without spreading them. Key 9 is all joints 0.
    JointPositionCommand curl(hand.get_description());
    curl.target = {
        0.0, 0.5, 0.0, 0.5,  // thumb   j0 j1 j2 j3
        0.0, 1.0, 1.0,       // index   j1 j2 j3
        0.0, 1.0, 1.0,       // middle
        0.0, 1.0, 1.0,       // ring
        0.0, 1.0, 1.0};      // baby

    JointPositionCommand zero(hand.get_description());

    print_line("info", "every key is taken in every state, and what the SDK does prints above the keys");
    print_line("info", "one keypress, no enter, 0 or ctrl-c to quit");
    std::printf("\n");

    const RawKeys raw_keys;

    // stdin is polled, so the block is redrawn while nothing is typed.
    struct pollfd stdin_poll = {STDIN_FILENO, POLLIN, 0};

    bool status_drawn = false;
    Diagnostics diagnostics(hand.get_description());

    while (!g_shutdown.load()) {
      // Logs since the last pass come out first, above the block.
      flush_queued_logs(status_drawn);

      hand.get_diagnostics(diagnostics);
      draw_status(diagnostics, status_drawn);

      if (poll(&stdin_poll, 1, 100) <= 0) continue;  // nothing typed: redraw and wait again

      // One read swallows the whole escape sequence of an arrow or function key.
      char       buffer[8] = {0};
      const auto count     = ::read(STDIN_FILENO, buffer, sizeof(buffer));
      if (count <= 0) break;  // Ctrl-D, or stdin closed
      const char choice = buffer[0];

      if (choice == '\033') continue;                                   // arrow or function key
      if (choice == '\n' || choice == '\r' || choice == ' ') continue;  // Enter is not needed
      if (choice == '0' || choice == 'q') break;

      erase_status(status_drawn);       // hand the screen over to this round's output
      flush_queued_logs(status_drawn);  // and clear the queue before direct printing starts

      // Printed after the call's own log lines.
      std::string outcome;
      const char* outcome_level = "info";

      const DirectLogs direct_logs;  // for the length of the call, log lines print themselves

      try {
        switch (choice) {
          case '1':
            // Disconnected only. A no-op in Connected, refused in Running.
            hand.connect();
            break;

          case '2':
            // Connected only, a no-op in Running. Blocks until the drives are enabled.
            hand.run();
            break;

          case '3':
            // Running, a no-op in Connected. Blocks until the stop is confirmed.
            hand.stop();
            break;

          case '4':
            // Connected or Running, enabling the drives if needed.
            hand.home();
            break;

          case '5':
            // Faulted or Connected. From Faulted, homing_state goes back to NotRun.
            hand.clear_fault();
            break;

          case '6':
            // Any state, a no-op in Disconnected. A running hand is stopped first.
            hand.disconnect();
            break;

          case '7':
            // Running and homed. Idle sends an effort of 0 while the drives stay on.
            outcome = hand.set_command(Idle{}) ? "set_command(Idle) returned true"
                                               : "set_command(Idle) returned false, refused";
            break;

          case '8':
          case '9': {
            // Running and homed. True means the command was stored, and the fingers then move.
            const bool                  is_curl = (choice == '8');
            const JointPositionCommand& pose    = is_curl ? curl : zero;
            outcome = hand.set_command(pose)
                          ? std::string("set_command(JointPositionCommand) returned true, ") +
                                (is_curl ? "curling in" : "opening back out")
                          : std::string("set_command(JointPositionCommand) returned false, refused");
            break;
          }

          default:
            outcome       = std::string("no such command: '") + choice + "'";
            outcome_level = "warn";
            break;
        }
      } catch (const Exception& error) {
        // A refused lifecycle call throws, and the SDK does not log it on the console.
        outcome       = error.what();
        outcome_level = "error";
      }

      flush_queued_logs(status_drawn);  // whatever the SDK logged while the call was running
      if (!outcome.empty()) print_line(outcome_level, "%s", outcome.c_str());
      std::printf("\n");  // a blank line between this round and the block that returns below
    }

    flush_queued_logs(status_drawn);
    erase_status(status_drawn);
    print_line("info", "leaving, the manager stops the hand and closes the link");

    // The console gets the log back before the manager logs its stop on the way out.
    set_log_callback(nullptr);
    set_log_to_console(true);
  } catch (const Exception& error) {
    // Only create() throws out here. Refusals inside the loop are caught above.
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

void queue_log_line(const LogRecord& record)
{
  const LogLevel level = record.level;
  const char* tag = "log";
  switch (level) {
    case LogLevel::Trace: tag = "trace"; break;
    case LogLevel::Debug: tag = "debug"; break;
    case LogLevel::Info: tag = "info"; break;
    case LogLevel::Warn: tag = "warn"; break;
    case LogLevel::Error: tag = "error"; break;
    case LogLevel::Critical: tag = "critical"; break;
    case LogLevel::Off: return;
  }
  // Warnings and errors get a colour.
  const char* color = (level >= LogLevel::Error) ? "\033[31m" : (level == LogLevel::Warn ? "\033[33m" : "\033[90m");

  const std::string code = record.code == 0 ? std::string() : "[E" + std::to_string(record.code) + "] ";
  const std::string line =
      std::string("  ") + color + "[" + record.logger + "] [" + tag + "] " + code + record.message + "\033[0m";

  std::lock_guard<std::mutex> lock(g_log_mutex);
  if (g_log_direct.load()) {
    std::printf("%s\n", line.c_str());
    std::fflush(stdout);
    return;
  }
  if (g_log_lines.size() >= kMaxQueuedLogs) return;
  g_log_lines.push_back(line);
}

const char* color_of(HandLifecycle lifecycle)
{
  switch (lifecycle) {
    case HandLifecycle::Disconnected: return "\033[90m";  // grey: nothing open yet
    case HandLifecycle::Connected: return "\033[36m";     // cyan: link up, drives off
    case HandLifecycle::Running: return "\033[1;32m";     // green: control loop live
    case HandLifecycle::Faulted: return "\033[1;31m";     // red: clear_fault() or disconnect()
  }
  return kReset;
}

const char* color_of(HomingState state)
{
  switch (state) {
    case HomingState::NotRun: return "\033[90m";
    case HomingState::InProgress: return "\033[33m";
    case HomingState::Succeeded: return "\033[1;32m";
    case HomingState::Failed: return "\033[1;31m";
  }
  return kReset;
}

void erase_status(bool& drawn)
{
  if (!drawn) return;
  std::printf("\033[%dA\033[J", kStatusLines);
  drawn = false;
}

void draw_status(const Diagnostics& diagnostics, bool& drawn)
{
  if (drawn) std::printf("\033[%dA", kStatusLines);

  // Misses and rejected commands stay grey until they move off zero.
  const LoopHealth& loop     = diagnostics.loop_health;
  const char* miss_color     = loop.deadline_misses > 0 ? "\033[33m" : kDim;
  const char* rejected_color = diagnostics.rejected_command_count > 0 ? "\033[33m" : kDim;

  std::printf("\033[K %s── keys %s%s\n", kDim, kRule, kReset);
  std::printf("\033[K   %s1%s connect   %s2%s run   %s3%s stop   %s4%s home   %s5%s clear_fault   %s6%s disconnect\n",
              kBold, kReset, kBold, kReset, kBold, kReset, kBold, kReset, kBold, kReset, kBold, kReset);
  std::printf("\033[K   %sset_command%s  %s7%s Idle   %s8%s joints curl   %s9%s joints zero      %s0%s quit\n",
              kDim, kReset, kBold, kReset, kBold, kReset, kBold, kReset, kBold, kReset);
  std::printf("\033[K %s── state %s%s\n", kDim, kRule, kReset);
  std::printf("\033[K   %slifecycle%s %s● %-12s%s   %shoming%s %s● %-10s%s\n",
              kDim, kReset, color_of(diagnostics.lifecycle), to_string(diagnostics.lifecycle), kReset,
              kDim, kReset, color_of(diagnostics.homing_state), to_string(diagnostics.homing_state), kReset);
  std::printf("\033[K   %scycles%s %-10llu %smisses%s %s%-6llu%s %speriod%s %5.2f ms  %scompute%s %5.2f ms  "
              "%srejected%s %s%llu%s\n",
              kDim, kReset, static_cast<unsigned long long>(loop.cycles),
              kDim, kReset, miss_color, static_cast<unsigned long long>(loop.deadline_misses), kReset,
              kDim, kReset, loop.period_ms,
              kDim, kReset, loop.compute_ms,
              kDim, kReset, rejected_color,
              static_cast<unsigned long long>(diagnostics.rejected_command_count), kReset);
  std::printf("\033[K %s─────────%s%s\n", kDim, kRule, kReset);
  std::fflush(stdout);

  drawn = true;
}

void flush_queued_logs(bool& drawn)
{
  std::vector<std::string> lines;
  {
    std::lock_guard<std::mutex> lock(g_log_mutex);
    if (g_log_lines.empty()) return;
    lines.swap(g_log_lines);
  }
  erase_status(drawn);
  for (const std::string& line : lines) std::printf("%s\n", line.c_str());
}
}  // namespace
