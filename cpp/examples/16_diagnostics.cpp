// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

// AIDIN Hand Gen2 SDK, a monitor that reads Diagnostics and prints it
//
// This example only observes. It connects and reads, and it never enables the drives: no
// run(), no home(), no set_command(). Leave it running alongside another program, or on its
// own, and it reports what the control and communication loop is doing.
//
// The live display refreshes twice a second and covers the alert, the loop fields, the
// deadline miss rate computed from their differences rather than from the totals, and any
// actuator issue or error code. The last section prints the diagnostic record the guide asks
// for — the whole set of values worth keeping when something needs explaining afterwards.
//
// Pull the CAN cable while it runs and the lifecycle turns to Faulted about 100 ms later, with
// error_code 403, at which point the cycle counter and the timestamp both stop advancing. That
// pair stopping together is the signal; neither one alone tells you frames are still arriving.
//
// Run as: 16_diagnostics [right|left] [interface=can0] [hand_model=gen2|gen2b]
// Needs a real hand, and moves nothing. Ctrl-C prints the record and finishes.

#include <array>
#include <atomic>
#include <chrono>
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
// SIGINT only asks the display loop to stop, so the record below still gets printed and the
// HandManager destructor still closes the link.
std::atomic<bool> g_shutdown{false};
}  // namespace

int main(int argc, char** argv)
{
  std::signal(SIGINT, [](int) { g_shutdown.store(true); });

  const HandSide side = (argc > 1 && std::string(argv[1]) == "left") ? HandSide::Left : HandSide::Right;
  const std::optional<HandModel> hand_model = parse_hand_model(argc > 3 ? argv[3] : "gen2");
  if (!hand_model) {
    std::fprintf(stderr, "[example] hand_model must be gen2 or gen2b, got %s\n", argv[3]);
    return 1;
  }

  try {
    HandConfig config{argc > 2 ? argv[2] : "can0", side, *hand_model};
    config.auto_home = false;  // this example never leaves Connected

    HandManager manager;
    Hand hand = manager.create(config);
    hand.connect();

    std::printf("[example] monitoring — pull the CAN cable to watch the lifecycle fault. Ctrl-C to finish.\n\n");

    // Previous totals, so the miss rate below is over the last interval rather than over the
    // whole session. A rate computed from the totals hides a burst that has since stopped.
    std::uint64_t previous_cycles = 0;
    std::uint64_t previous_misses = 0;

    while (!g_shutdown.load()) {
      // 1) One read of each, in that order, and everything below works from these two copies.
      //    Calling again mid-line would mix two cycles into one row.
      const Diagnostics diagnostics = hand.get_diagnostics();
      const HandState   state       = hand.get_state();
      const LoopHealth& loop        = diagnostics.loop_health;

      // 2) The miss rate over this interval. deadline_misses counts cycles whose processing ran
      //    past the 2 ms period, and what matters is the trend rather than any single spike.
      const std::uint64_t delta_cycles = loop.cycles - previous_cycles;
      const std::uint64_t delta_misses = loop.deadline_misses - previous_misses;
      const double        miss_rate    = delta_cycles > 0
                                             ? static_cast<double>(delta_misses) / static_cast<double>(delta_cycles)
                                             : 0.0;
      previous_cycles = loop.cycles;
      previous_misses = loop.deadline_misses;

      // 3) The alert, the loop fields, and the timestamp that should be advancing with them.
      //    alert is the one value to show, computed by the SDK from the rest of Diagnostics.
      //    error_code is 0 until the lifecycle turns to Faulted, and then names the cause.
      std::printf("\r\033[K[example] %-12s alert %-5s error %3u %-10s | cycles %10llu  miss %8llu (%.2f%% now)"
                  "  period %5.3f ms  compute %5.3f ms  ts %s",
                  to_string(diagnostics.lifecycle), to_string(diagnostics.alert),
                  static_cast<unsigned>(diagnostics.error_code),
                  to_string(diagnostics.homing_state),
                  static_cast<unsigned long long>(loop.cycles),
                  static_cast<unsigned long long>(loop.deadline_misses),
                  miss_rate * 100.0, loop.period_ms, loop.compute_ms,
                  state.timestamp == 0 ? "unset" : "advancing");
      std::fflush(stdout);

      // 4) An issue or an error code on any actuator, printed on its own line so it scrolls into
      //    the history instead of being overwritten. issue is what the SDK holds against the
      //    actuator, and actuator_error_code is what the actuator reports about itself.
      for (std::size_t a = 0; a < kActuatorCount; ++a) {
        const ActuatorHealth& health = diagnostics.actuator_health[a];
        if (health.issue != ActuatorIssue::None || health.actuator_error_code != ActuatorErrorCode::None) {
          std::printf("\n  [example] actuator %2zu: issue %s, error code %s, enabled = %s\n", a,
                      to_string(health.issue), to_string(health.actuator_error_code),
                      health.enabled ? "yes" : "no");
        }
      }

      std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
    std::printf("\n\n");

    // 5) The diagnostic record. Read each buffer once, take a monotonic timestamp alongside
    //    them, and keep the lot together. The cycle counter is not an index the two reads
    //    share, so lining records up afterwards is done by these two clocks.
    const Diagnostics diagnostics = hand.get_diagnostics();
    const HandState   state       = hand.get_state();
    const auto        monotonic_ns =
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count();

    std::printf("[example] diagnostic record\n");
    std::printf("  monotonic_ns     %lld\n", static_cast<long long>(monotonic_ns));
    std::printf("  state.timestamp  %lld\n", static_cast<long long>(state.timestamp));
    std::printf("  alert            %s\n", to_string(diagnostics.alert));
    std::printf("  lifecycle        %s\n", to_string(diagnostics.lifecycle));
    std::printf("  error_code       %u\n", static_cast<unsigned>(diagnostics.error_code));
    std::printf("  homing_state     %s\n", to_string(diagnostics.homing_state));
    std::printf("  rejected_cmds    %llu\n",
                static_cast<unsigned long long>(diagnostics.rejected_command_count));
    std::printf("  cycles           %llu\n",
                static_cast<unsigned long long>(diagnostics.loop_health.cycles));
    std::printf("  deadline_misses  %llu\n",
                static_cast<unsigned long long>(diagnostics.loop_health.deadline_misses));
    std::printf("  period_ms        %.3f\n", diagnostics.loop_health.period_ms);
    std::printf("  compute_ms       %.3f\n", diagnostics.loop_health.compute_ms);

    // The ms between frames of each CAN frame, a mean over the last second. 0 is a frame that
    // never arrived and -1 one that stopped for 100 ms, so neither is a fast link.
    const LinkHealth& link = diagnostics.link_health;
    std::printf("  link_health ms   position %.2f  velocity %.2f  current %.2f  status_word %.2f\n",
                link.position, link.velocity, link.current, link.status_word);
    std::printf("                   thumb %.2f  index %.2f  middle %.2f  ring %.2f  baby %.2f\n",
                link.thumb, link.index, link.middle, link.ring, link.baby);
    std::printf("                   palm1_upper %.2f  palm1_lower %.2f  palm2 %.2f\n",
                link.palm1_upper, link.palm1_lower, link.palm2);

    // 6) The measurements, per actuator, with the actuator's health beside them.
    std::printf("  actuators        idx  position_cnt  velocity_rpm   current_mA  en issue / error code\n");
    for (std::size_t a = 0; a < kActuatorCount; ++a) {
      const ActuatorHealth& health = diagnostics.actuator_health[a];
      std::printf("                   %3zu  %12d  %12d  %11d  %2s %s / %s\n", a,
                  state.actuators.position_count[a], state.actuators.velocity_rpm[a],
                  state.actuators.current_mA[a],
                  health.enabled ? "y" : "n",
                  to_string(health.issue), to_string(health.actuator_error_code));
    }

    // 7) Joint positions, all 21 of them.
    std::printf("  joints rad      ");
    for (std::size_t j = 0; j < kJointCount; ++j) {
      std::printf(" %+.4f", state.joints.position_rad[j]);
      if (j % 7 == 6) std::printf("\n                  ");
    }
    std::printf("\n");

    // 8) The command echo. A setpoint mode of None has to be recorded as its own case: writing
    //    it down as 0 makes "outside a control session" and "commanded zero torque" the same
    //    entry, and they are not the same thing at all.
    std::printf("  source           %s\n", to_string(state.commanded.source));
    switch (state.commanded.setpoint_mode) {
      case SetpointMode::None:
        std::printf("  setpoint         None, no setpoint, which is not a setpoint of 0\n");
        break;
      case SetpointMode::ActuatorPosition:
        std::printf("  setpoint         ActuatorPosition, a0 %.0f cnt\n", state.commanded.setpoint[0]);
        break;
      case SetpointMode::ActuatorEffort:
        std::printf("  setpoint         ActuatorEffort, a0 %.1f\n", state.commanded.setpoint[0]);
        break;
    }

    // 9) The settings in force, read back from the hand rather than from what the application
    //    remembers setting. Nothing here has set them, so these are the defaults.
    const JointPositionConfig  position  = hand.get_joint_position_config();
    const JointImpedanceConfig impedance = hand.get_joint_impedance_config();
    std::printf("  max_effort       a0 %.0f\n", hand.get_max_effort()[0]);
    std::printf("  joint_position   filter %s, cutoff %.1f Hz, deadband %.6f rad\n",
                position.filter_enabled ? "on" : "off", position.cutoff_freq, position.deadband);
    std::printf("  joint_impedance  filter %s, cutoff %.1f Hz, stiffness j0 %.2f\n",
                impedance.filter_enabled ? "on" : "off", impedance.cutoff_freq, impedance.stiffness[0]);

    // 10) The config the hand was created with belongs in the record too. disabled_actuators
    //     most of all: an actuator on that list reports nothing because it is not reported on
    //     at all, which reads exactly like a healthy one.
    std::printf("  connection_mode  %s\n", to_string(config.connection_mode));
    std::printf("  safety_policy    hand %s, tactile %s\n",
                to_string(config.hand_safety_policy), to_string(config.tactile_safety_policy));
    std::printf("  disabled_actuators none\n");

    // 11) What the hand reported about itself on connect(). A field the hand does not report
    //     stays empty, so an empty one is recorded as such rather than as a value.
    const HandInfo info = hand.get_hand_info();
    std::printf("  serial_number    %s\n", info.serial_number.empty() ? "(not reported)" : info.serial_number.c_str());
    std::printf("  firmware_version %s\n",
                info.firmware_version.empty() ? "(not reported)" : info.firmware_version.c_str());
    std::printf("  hand_model       %s\n", info.hand_model ? to_string(*info.hand_model) : "(not reported)");
    std::printf("\n[example] done\n");
  } catch (const Exception& error) {
    std::printf("\n[example] failed: %s\n", error.what());
    return 1;
  }

  return 0;
}
