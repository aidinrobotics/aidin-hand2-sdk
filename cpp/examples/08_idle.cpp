// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

// AIDIN Hand Gen2 SDK, Idle, and how long a command lasts
//
// Idle is the empty command: no target field, no controller, an actuator effort of 0 sent every
// cycle. The drives stay enabled through it, so a finger moved by hand still meets resistance.
// That is what separates it from stop(), which takes the torque away altogether, and the two
// are printed one after the other here so the difference is a number rather than a claim.
//
// Idle is also where the SDK puts the stored command when the hand leaves Running. A command
// only lives while the lifecycle is Running, and the last part of this example walks the two
// paths back into Running to print which command each one starts from.
//
// Run as: 08_idle [right|left] [interface=can0] [hand_model=gen2|gen2b]
// Needs a real hand. home() drives every finger into its hard stop. Push a finger around
// during the Idle passes to feel the resistance the printed numbers are describing.

#include <array>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <csignal>
#include <string>
#include <thread>

#include <aidin_hand2/aidin_hand2.hpp>

using namespace aidin_hand2;

namespace
{
// A signal only asks the loops to stop. The HandManager destructor is what confirms the quick
// stop and closes the link, so the point is to leave the loop and reach that destructor.
std::atomic<bool> g_shutdown{false};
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
    config.auto_home = false;

    HandManager manager;
    Hand hand = manager.create(config);
    hand.connect();
    hand.set_max_effort(600.0);

    // 1) Idle is refused outside Running like every other command: the drives have to be on
    //    for an effort of 0 to mean anything.
    try {
      hand.set_command(Idle{});
      std::printf("[example] Idle was accepted in Connected, which the SDK is not supposed to allow\n");
    } catch (const Exception& error) {
      std::printf("[example] in Connected: %s\n\n", error.what());
    }

    // 2) In Running it goes through even before homing. Every other command needs
    //    homing_state to be Succeeded first, because it needs an absolute reference; Idle
    //    asks for no position, so it needs none.
    hand.run();
    hand.set_command(Idle{});
    std::printf("[example] in Running before homing — accepted, mode = %s\n\n",
                to_string(hand.get_command_mode()));

    // 3) Idle sends an effort of 0 rather than nothing at all, so the SDK is still commanding
    //    the hand. The distinction matters when reading state back: source is not None. Before
    //    homing the SDK counts this Idle as its own, so source reads Internal rather than
    //    Command, and the setpoint echo stays empty until a homed command is sent.
    std::printf("[example] Idle with the actuators enabled — push a finger and it resists\n");
    for (int i = 0; i < 25 && !g_shutdown.load(); ++i) {
      const HandState state = hand.get_state();
      std::printf("\r\033[K  [example] source %-10s  mode %-6s  |  measured a0 %6d mA  vel %6d rpm",
                  to_string(state.commanded.source),
                  to_string(state.commanded.command_mode),
                  state.actuators.current_mA[0], state.actuators.velocity_rpm[0]);
      std::fflush(stdout);
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    std::printf("\n\n");

    // 4) stop() is the other way to get to zero torque, and it is not the same thing. The
    //    drives go to quick stop and the hand returns to Connected, so nothing is being
    //    commanded any more: source changes to None and the finger goes slack.
    hand.stop();
    std::printf("[example] after stop() — push the same finger and it moves freely\n");
    for (int i = 0; i < 25 && !g_shutdown.load(); ++i) {
      const HandState state = hand.get_state();
      std::printf("\r\033[K  [example] source %-10s  |  measured a0 %6d mA  vel %6d rpm",
                  to_string(state.commanded.source),
                  state.actuators.current_mA[0], state.actuators.velocity_rpm[0]);
      std::fflush(stdout);
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    std::printf("\n\n");

    // 5) Command lifetime. A command lives until the next set_command(), but leaving Running
    //    ends it, because Running is the only state that accepts one. Coming back, the SDK
    //    fills in a first command rather than leaving the drives uncommanded.
    //
    //    Homing is one such path, and it lands on an ActuatorPositionCommand of 1000 on every
    //    actuator, which holds the fingers just off the hard stops it found.
    hand.home();
    std::printf("[example] back in Running by homing, mode = %s\n",
                to_string(hand.get_command_mode()));

    // 6) A joint target, so there is something other than the SDK's fill-in to lose.
    JointPositionCommand flex(hand.get_description());
    // Active joint 5, one of the index finger's flexion joints. The command's index space is
    // the active-joint one: 4 entries for the thumb, then 3 per long finger.
    flex.target[5] = 30.0 * 3.14159265358979323846 / 180.0;  // rad
    hand.set_command(flex);
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));
    std::printf("[example] sent a joint target, mode = %s\n", to_string(hand.get_command_mode()));

    // 7) stop() then run() is the other path. run() holds the measured pose until the first
    //    set_command() rather than reinstating the joint target, so the flexed pose stays but
    //    the command behind it does not — send the pose you want again after every return to
    //    Running.
    hand.stop();
    hand.run();
    std::printf("[example] stopped and ran again, mode = %s — the joint target is gone\n\n",
                to_string(hand.get_command_mode()));

    // 8) Those are the only two ways back, so a clear_fault() out of Faulted, which lands in
    //    Connected, also ends in one of them. Idle is never filled in on the way back; it is
    //    zero effort with the drives on, sent only when asked for, as here.
    hand.set_command(Idle{});
    hand.stop();
    std::printf("[example] done — Idle keeps the actuators enabled, stop() does not\n");
  } catch (const Exception& error) {
    std::printf("\n[example] failed: %s\n", error.what());
    return 1;
  }

  return 0;
}
