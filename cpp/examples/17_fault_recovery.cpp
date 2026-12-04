// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

// AIDIN Hand Gen2 SDK, catching an Exception and getting back out of Faulted
//
// create -> connect -> home -> run -> command loop, and on a failure that connecting again may
// fix: wait -> clear_fault() -> home -> run -> command loop again
// Every failure arrives as one type, Exception, whose code() is the number in error_codes.hpp;
// can_retry() says whether connecting again may fix it, and clear_fault() is the way out of
// Faulted, which costs the homing and the command
//
// Run as: 17_fault_recovery [right|left] [interface=can0] [hand_model=gen2|gen2b]
// Needs a real hand, and home() drives every finger into its hard stop, so clear the space
// around the hand before running. Nothing here provokes a fault on purpose: to watch the
// recovery path, unplug the CAN cable or switch the hand power off while the loop is running,
// then put it back. The example keeps trying until it does, or until Ctrl-C

#include <algorithm>
#include <array>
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
// SIGINT only asks the loops to stop. The HandManager destructor is what confirms the quick
// stop and closes the link, so the point is to leave the loop and reach that destructor
std::atomic<bool> g_shutdown{false};
}  // namespace

// The hundreds digit of the number, as error_codes.hpp groups them, so a caught error says
// where to look first
const char* what_to_check(const Exception& error)
{
  switch (error.code() / 100) {
    // The calling code is wrong
    case 1:
      return "this program: fix the argument";
    case 2:
      return "this program: fix the call order";

    // The environment, which connecting again may fix once it is put right
    case 3:
      return "the PC: CAN interface, its setup and permissions";
    case 4:
      return "the link: CAN cable and hand power";

    // The actuators, which a person has to look at before the hand runs again
    case 5:
      return "the actuators: actuator_health in Diagnostics and the log";

    // A fault in the SDK itself: the loop or an unforeseen path failed, not the caller
    case 6:
    case 9:
      return "the SDK: report it with the log";
  }
  return "the SDK: report it with the log";
}

int main(int argc, char** argv)
{
  std::signal(SIGINT, [](int) { g_shutdown.store(true); });

  const HandSide side = (argc > 1 && std::string(argv[1]) == "left") ? HandSide::Left : HandSide::Right;
  const std::optional<HandModel> hand_model = parse_hand_model(argc > 3 ? argv[3] : "gen2");
  if (!hand_model) {
    std::fprintf(stderr, "[example] hand_model must be gen2 or gen2b, got %s\n", argv[3]);
    return 1;
  }
  HandConfig config{argc > 2 ? argv[2] : "can0", side, *hand_model};

  // Off, because home() is called explicitly below; with true it is run() that homes
  config.auto_home = false;

  // The wait before trying again doubles from 1 s up to 10 s, so a link that stays down is
  // not hammered, and goes back to 1 s once a connect succeeds
  constexpr std::chrono::seconds kFirstRetryDelay{1};
  constexpr std::chrono::seconds kMaxRetryDelay{10};

  try {
    // 1) HandManager owns the resources and hands back a non-owning Hand
    HandManager manager;
    Hand hand = manager.create(config);

    // 2) Effort limit, percent of rated current
    //    Every new link reissues it, connect() and clear_fault() alike, which is why it is not
    //    set again below
    hand.set_max_effort(600.0);

    // 3) The command the loop holds, and the same one a recovery has to send again
    //    Active joint index: T[0..3] I[4..6] M[7..9] R[10..12] B[13..15]
    //    The abduction joints stay at 0
    constexpr std::array<bool, kActiveJointCount> is_abduction = {
        false, false, true,  false,   // thumb:  j0 j1 [j2=abd] j3
        true,  false, false,          // index:  [j1=abd] j2 j3
        true,  false, false,          // middle: [j1=abd] j2 j3
        true,  false, false,          // ring:   [j1=abd] j2 j3
        true,  false, false};         // baby:   [j1=abd] j2 j3
    constexpr double kHoldRad = 15.0 * 3.14159265358979323846 / 180.0;

    JointPositionCommand cmd(hand.get_description());
    cmd.target.assign(cmd.target.size(), 0.0);
    for (std::size_t j = 0; j < kActiveJointCount; ++j)
      if (!is_abduction[j]) cmd.target[j] = kHoldRad;

    // 4) Hold that pose for 10 s of healthy ticks, 100 ms each, counted across recoveries
    constexpr int kTicks = 100;
    int tick = 0;
    int recoveries = 0;
    std::chrono::seconds retry_delay = kFirstRetryDelay;

    while (tick < kTicks && !g_shutdown.load()) {
      try {
        // a) Back to Connected. From Faulted only clear_fault() and disconnect() are allowed:
        //    clear_fault() reopens the link and clears the actuator errors, and it blocks and
        //    throws if the link is still down. From Disconnected it is connect() instead
        if (hand.get_lifecycle() == HandLifecycle::Faulted) {
          hand.clear_fault();
          ++recoveries;
          const Diagnostics after = hand.get_diagnostics();
          std::printf("      [example] fault cleared, lifecycle=%s homing_state=%s\n",
                      to_string(after.lifecycle), to_string(after.homing_state));
        } else {
          hand.connect();
        }
        retry_delay = kFirstRetryDelay;

        // b) Home again when the reference is gone: a new link may mean a rebooted drive, so
        //    clear_fault() puts homing_state back to NotRun, and a joint target is refused
        //    until it reads Succeeded; the fingers move here
        if (hand.get_diagnostics().homing_state != HomingState::Succeeded) {
          hand.home();
        }

        // c) Enable the drives; after home() they are already enabled and this returns at once
        hand.run();

        // d) The command loop. The command goes out again every tick, which is also how a
        //    fault reaches this code: in Faulted set_command() throws the number of the cause,
        //    so there is nothing to poll for
        for (; tick < kTicks && !g_shutdown.load(); ++tick) {
          hand.set_command(cmd);

          // Once a second, so the healthy path stays readable
          if (tick % 10 == 0) {
            const Diagnostics diag = hand.get_diagnostics();
            std::printf("[%3d] [example] %s homing=%s cycles=%llu misses=%llu period=%.3fms\n", tick,
                        to_string(diag.lifecycle), to_string(diag.homing_state),
                        static_cast<unsigned long long>(diag.loop_health.cycles),
                        static_cast<unsigned long long>(diag.loop_health.deadline_misses),
                        diag.loop_health.period_ms);
          }

          std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
      } catch (const Exception& error) {
        // e) Only a failure of the CAN setup or the link is worth another try. An actuator,
        //    SDK or call order failure would fail the same way again, so a person has to look
        if (!can_retry(error)) {
          std::printf("\n[example] failed: %s\n", error.what());
          std::printf("[example] check %s\n", what_to_check(error));
          flush_log();
          return 1;
        }

        std::printf("[%3d] [example] %s\n", tick, error.what());
        std::printf("      [example] check %s, trying again in %lld s\n", what_to_check(error),
                    static_cast<long long>(retry_delay.count()));

        // Sleep in 100 ms steps, so Ctrl-C does not have to wait the delay out
        const auto retry_at = std::chrono::steady_clock::now() + retry_delay;
        while (std::chrono::steady_clock::now() < retry_at && !g_shutdown.load()) {
          std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        retry_delay = std::min(retry_delay * 2, kMaxRetryDelay);
      }
    }

    std::printf("[example] loop ended with %d fault(s) cleared\n", recoveries);

    // 5) Idle drops the torque while the drives are still enabled, then end the session
    //    A Ctrl-C during a wait leaves the hand Faulted, where only disconnect() is allowed
    if (hand.get_lifecycle() == HandLifecycle::Running) {
      hand.set_command(Idle{});
      hand.stop();
    }
    hand.disconnect();

    manager.destroy(hand);

    return 0;
  } catch (const Exception& error) {
    // Whatever failed, it arrives here as one type, and the number picks where to look;
    // a failure this far out is outside the loop: the set-up before it or the end after it
    std::printf("\n[example] failed: %s\n", error.what());
    std::printf("[example] check %s\n", what_to_check(error));
    flush_log();
    return 1;
  }
}
