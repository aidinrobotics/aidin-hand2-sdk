// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

// AIDIN Hand Gen2 SDK, homing and the reason every command waits for it
//
// Until homing succeeds there is no absolute reference, so the SDK refuses every command but
// Idle. This example sends one before homing to see that refusal, then homes, then sends the
// same command again — the printed E205 and the printed success are the same call.
//
// home() blocks until it finishes, so the encoder counts are printed on either side of it
// rather than during. What they show is the reference being built: nothing meaningful before,
// the hard stop at 0 straight after, and 1000 once the fingers back off it.
//
// Run as: 04_homing [right|left] [interface=can0] [hand_model=gen2|gen2b]
// Needs a real hand. home() drives every finger into its hard stop, so clear the space around
// the hand and keep your hands off it until the run finishes.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdio>
#include <csignal>
#include <string>
#include <thread>

#include <aidin_hand2/aidin_hand2.hpp>

using namespace aidin_hand2;

namespace
{
// A signal only asks the wait loop to stop. It cannot cut home() short — that call blocks inside
// the SDK — so Ctrl-C during homing takes effect once homing returns.
std::atomic<bool> g_shutdown{false};

// All 16 actuators are printed, eight to a row, because one row of sixteen would wrap on an
// 80-column terminal and a wrapped row is worse than a split one. Every column is the same
// width, so an index sits directly above its count.
constexpr int kFieldWidth    = 7;
constexpr int kColumnsPerRow = 8;
constexpr int kRuleWidth     = kFieldWidth * kColumnsPerRow;

void print_rule(char fill)
{
  for (int i = 0; i < kRuleWidth; ++i) std::putchar(fill);
  std::putchar('\n');
}

void print_section(const char* title)
{
  std::putchar('\n');
  print_rule('=');
  std::printf("[example] %s\n", title);
  print_rule('-');
}

// A dotted rule separates the a0-a7 block from the a8-a15 one, so the two index rows do not
// read as one wrapped row.
void print_count_table(const HandDescription& description, const HandState& state)
{
  for (std::size_t base = 0; base < description.actuator_count; base += kColumnsPerRow) {
    const std::size_t end = std::min(base + kColumnsPerRow, description.actuator_count);
    if (base > 0) print_rule('.');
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
    config.auto_home = false;  // home() is called below, so run() must not do it as well

    HandManager manager;
    Hand hand = manager.create(config);
    const HandDescription& description = hand.get_description();
    hand.connect();

    // 1) Cap the current before anything moves. Homing pushes into a hard stop on purpose, and
    //    this is the cap it pushes with.
    hand.set_max_effort(600.0);  // % of rated current × 10, so 60 %

    std::printf("[example] homing_state = %s\n\n", to_string(hand.get_diagnostics().homing_state));

    // 2) A joint target without a reference. Every command needs the drives on, so run() comes
    //    first; with auto_home off it enables them without homing, and they hold where they are.
    //    The SDK still refuses the target, and the number says why: E205 is the call order
    //    being wrong, not the target.
    hand.run();
    JointPositionCommand zero_pose(description);
    try {
      hand.set_command(zero_pose);
      std::printf("[example] the command was accepted, which the SDK is not supposed to allow yet\n");
    } catch (const Exception& error) {
      std::printf("[example] before homing: %s\n\n", error.what());
    }

    // 3) Idle is the exception. It needs no reference because it sends an effort of 0.
    hand.set_command(Idle{});
    std::printf("[example] Idle was accepted before homing, since it asks for no position\n\n");

    // 4) The counts before homing. They are whatever the drives happened to power up with.
    const HandState before = hand.get_state();
    print_section("counts before homing — no reference yet, so these mean nothing");
    print_count_table(description, before);

    // 5) home() blocks until every finger has reached its hard stop and the zero has been
    //    written. It takes a few seconds, and it enables the drives itself when they are off,
    //    so the run() above was for the commands in steps 2 and 3 rather than for this call.
    print_section("homing — every finger travels to its hard stop");
    hand.home();
    std::printf("[example] home() returned, homing_state = %s\n\n", to_string(hand.get_diagnostics().homing_state));

    // 6) The counts after homing. They are now measured from the hard stops, which is what
    //    makes a joint target mean the same thing on every run. Every one of them reads about 0:
    //    count 0 is the hard stop itself, and the fingers are still pressed into it at this
    //    instant. The SDK then holds them 1000 counts off it.
    const HandState after = hand.get_state();
    print_section("counts after homing, the hard stop itself, so every one reads about 0");
    print_count_table(description, after);

    // 7) The same command as step 2, unchanged. Homing is the only thing that happened in
    //    between, and homing also left a command holding 1000 counts, so this replaces it.
    //    Its 0 rad targets are count 0, the hard stop, so the SDK sends each one at 1000.
    hand.set_command(zero_pose);
    std::printf("[example] after homing — the same command was accepted\n\n");

    // 8) Give the fingers 2 s to leave the hard stop, then print the counts once. This is the
    //    half of the reference the table in step 6 cannot show on its own: 0 was the stop
    //    itself, and 1000 is the least target the SDK sends.
    //
    //    The wait prints nothing. Redrawing a table in place would need the cursor moved back
    //    over it, and the RT logging thread writes to stderr at times of its own — one log line
    //    landing mid-table shifts everything down, and every redraw after it is off by a line.
    for (int i = 0; i < 20 && !g_shutdown.load(); ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    print_section("settled off the hard stop, every count reads about 1000");
    print_count_table(description, hand.get_state());

    // 9) A failed homing is E504, whose message names the actuators, and a fault later on costs
    //    the reference: clear_fault() from Faulted reopens the link and puts homing_state back
    //    to NotRun, so a recovered hand has to be homed again before it takes a command.
    hand.stop();
    std::printf("[example] done, homing_state stays %s until a new connect() or a clear_fault() from Faulted\n",
                to_string(hand.get_diagnostics().homing_state));
  } catch (const Exception& error) {
    // An E504 here is homing itself failing, and the message names the actuators that did not
    // reach their stop.
    std::printf("\n[example] failed: %s\n", error.what());
    return 1;
  }

  return 0;
}
