// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

// AIDIN Hand Gen2 SDK, catching an Exception and getting back out of Faulted
//
// create -> connect -> home -> run -> command loop, and on a failure that connecting again may
// fix: wait -> clear_fault() -> home -> run -> command loop again
// A failed lifecycle call throws Exception, and a fault in the loop shows as set_command()
// returning false. can_reconnect() says whether trying again may fix either
//
// Run as: 17_fault_recovery [left|right] [interface=can0] [hand_model=gen2|gen2b]
// Needs a real hand, and home() drives every finger into its hard stop. To watch a recovery,
// unplug the CAN cable or switch the hand power off while the loop runs, then put it back

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <csignal>
#include <string>
#include <thread>

#include <aidin_hand2/aidin_hand2.hpp>

using namespace aidin_hand2;

namespace
{
constexpr const char* kName = "[example17]";

// Writes "[time] [name] [level] " in the layout of the SDK console log
void print_prefix(const char* level);
// One line in the layout of the SDK console log
void print_line(const char* level, const char* format, ...);

// A signal only asks the loops to stop, so the HandManager destructor can close the link
std::atomic<bool> g_shutdown{false};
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

  // Off, because home() is called explicitly below
  config.auto_home = false;

  // The wait before trying again doubles from 1 s up to 10 s, and resets after a connect
  constexpr std::chrono::seconds kFirstRetryDelay{1};
  constexpr std::chrono::seconds kMaxRetryDelay{10};

  try {
    // 1) HandManager owns the resources and hands back a non-owning Hand
    HandManager manager;
    Hand hand = manager.create(config);

    // 2) Effort limit, 0.1 % of rated current. Every new link reissues it
    hand.set_max_effort(600.0);

    // 3) The command the loop holds, with the abduction joints at 0
    constexpr double kHoldRad = 15.0 * 3.14159265358979323846 / 180.0;

    const HandDescription& description = hand.get_description();
    JointPositionCommand command(description);
    for (std::size_t j = 0; j < description.active_joint_count; ++j) {
      // The abduction joint is joint2 on the thumb and joint1 on the other fingers
      const std::size_t joint = description.active_joints[j];
      const bool thumb = description.joint_finger[joint] == Finger::Thumb;
      const bool abduction = description.joint_names[joint].find(thumb ? "_joint2" : "_joint1") != std::string::npos;
      if (!abduction) command.target[j] = kHoldRad;
    }

    // 4) Hold that pose for 100 healthy ticks of 100 ms, counted across recoveries
    constexpr int kTicks = 100;
    int tick = 0;
    int recoveries = 0;
    std::chrono::seconds retry_delay = kFirstRetryDelay;
    Diagnostics diagnostics(description);

    // Waits and returns true when can_reconnect() allows another try, otherwise returns false
    const auto wait_to_retry = [&](std::uint16_t code, const std::string& text) {
      if (!can_reconnect(code)) {
        print_line("error", "failed: %s", text.c_str());
        flush_log();
        return false;
      }

      print_line("warn", "%s, trying again in %lld s", text.c_str(),
                 static_cast<long long>(retry_delay.count()));

      // Sleep in 100 ms steps, so Ctrl-C does not have to wait the delay out
      const auto retry_at = std::chrono::steady_clock::now() + retry_delay;
      while (std::chrono::steady_clock::now() < retry_at && !g_shutdown.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
      retry_delay = std::min(retry_delay * 2, kMaxRetryDelay);
      return true;
    };

    while (tick < kTicks && !g_shutdown.load()) {
      try {
        // a) Back to Connected: clear_fault() from Faulted, connect() from Disconnected
        if (hand.get_lifecycle() == HandLifecycle::Faulted) {
          hand.clear_fault();
          ++recoveries;
        } else {
          hand.connect();
        }
        retry_delay = kFirstRetryDelay;

        // b) Home again when the reference is gone; the fingers move here
        hand.get_diagnostics(diagnostics);
        if (diagnostics.homing_state != HomingState::Succeeded) {
          hand.home();
        }

        // c) Enable the drives; after home() they are already enabled
        hand.run();

        // d) The command loop. set_command() returns false once the hand is Faulted
        for (; tick < kTicks && !g_shutdown.load(); ++tick) {
          if (!hand.set_command(command)) break;

          // Once a second
          if (tick % 10 == 0) {
            hand.get_diagnostics(diagnostics);
            print_line("info", "tick %3d %s homing=%s cycles=%llu misses=%llu period=%.3fms", tick,
                       to_string(diagnostics.lifecycle), to_string(diagnostics.homing_state),
                       static_cast<unsigned long long>(diagnostics.loop_health.cycles),
                       static_cast<unsigned long long>(diagnostics.loop_health.deadline_misses),
                       diagnostics.loop_health.period_ms);
          }

          std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }

        // e) A refused command in the loop is a fault, whose number Diagnostics::error_code holds
        hand.get_diagnostics(diagnostics);
        if (diagnostics.lifecycle == HandLifecycle::Faulted &&
            !wait_to_retry(diagnostics.error_code, "hand faulted (E" + std::to_string(diagnostics.error_code) + ")")) {
          return 1;
        }
      } catch (const Exception& error) {
        if (!wait_to_retry(error.code(), error.what())) return 1;
      }
    }

    print_line("info", "loop ended, %d fault(s) cleared", recoveries);

    // 5) End the session. A Ctrl-C during a wait leaves the hand Faulted, where stop() is refused
    if (hand.get_lifecycle() == HandLifecycle::Running) hand.stop();
    hand.disconnect();

    manager.destroy(hand);

    return 0;
  } catch (const Exception& error) {
    print_line("error", "failed: %s", error.what());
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
}  // namespace
