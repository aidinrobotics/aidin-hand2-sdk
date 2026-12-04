// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

// AIDIN Hand Gen2 SDK, a loop that keeps the lifecycle in Running on its own
//
// create -> loop { read the lifecycle -> fill in the missing step -> send the next waypoint }
// The switch sits inside the try rather than the catch, so a failed recovery call lands in the
// same handler, and the first cycle performs the initial connect from Disconnected
// A failure is tried again only when can_reconnect() says reconnecting may fix it. Any other
// failure stops the loop, because clearing it would move the fingers again before anyone looked
//
// Run as: 18_self_managed [right|left] [interface=can0] [hand_model=gen2|gen2b]
// Needs a real hand. auto_home is on, so the first run() drives every finger into its hard stop:
// clear the space around the hand before running. Ctrl-C leaves the loop and the HandManager
// destructor confirms the quick stop on the way out

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <string>
#include <thread>
#include <vector>

#include <aidin_hand2/aidin_hand2.hpp>

using namespace aidin_hand2;

namespace
{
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

// Fills command with the waypoint the elapsed time falls into, wrapping back to the first one.
// Driving it from the clock rather than a counter keeps the trajectory on time when a
// cycle is late. The target keeps its length, so the command is not allocated again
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

// 50 Hz on an absolute deadline, so a slow cycle does not push every later one
void wait_next_period()
{
  static auto next = std::chrono::steady_clock::now();
  next += std::chrono::milliseconds(20);
  std::this_thread::sleep_until(next);
}
}  // namespace

int main(int argc, char** argv)
{
  for (const int signal_number : {SIGINT, SIGTERM, SIGHUP, SIGTSTP}) {
    std::signal(signal_number, [](int) { g_shutdown.store(true); });
  }

  const HandSide side = (argc > 1 && std::string(argv[1]) == "left") ? HandSide::Left : HandSide::Right;
  const std::optional<HandModel> hand_model = parse_hand_model(argc > 3 ? argv[3] : "gen2");
  if (!hand_model) {
    std::fprintf(stderr, "[example] hand_model must be gen2 or gen2b, got %s\n", argv[3]);
    return 1;
  }

  try {
    HandConfig config{argc > 2 ? argv[2] : "can0", side, *hand_model};
    config.auto_home = true;  // run() homes before it enables control, again after a cleared fault

    // The destructor confirms the quick stop and closes the link, so there is no
    // stop()/disconnect() pair at the end
    HandManager manager;
    Hand hand = manager.create(config);
    hand.set_max_effort(600.0);          // percent of rated current, independent of the lifecycle

    // Made once at the hand's size, then refilled every cycle
    JointPositionCommand command(hand.get_description());

    // The last failure printed, so one that repeats every cycle prints once
    std::string last_error;

    // Set once a failure has been judged worth another try. A fault can land between two cycles,
    // so a Faulted hand is cleared only after its cause was seen: in Faulted, set_command()
    // throws the number of the cause
    bool retry_allowed = false;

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
        hand.set_command(command);
        retry_allowed = false;
        last_error.clear();
      } catch (const Exception& error) {
        // An actuator, SDK or call order failure would fail the same way on every cycle, so a
        // person has to look
        if (!can_reconnect(error)) {
          std::printf("[example] failed: %s\n", error.what());
          return 1;
        }

        // Skipping this cycle is enough: the switch on the next one performs whatever step is
        // still missing
        retry_allowed = true;
        if (last_error != error.what()) std::printf("[example] %s\n", error.what());
        last_error = error.what();
      }
      wait_next_period();
    }
  } catch (const Exception& error) {
    // Never started. The config was rejected, or the hand could not be created
    std::printf("[example] failed: %s\n", error.what());
    return 1;
  }
  return 0;
}
