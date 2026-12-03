// Purpose: the HomingSequence paths homing_sequence_test does not cover, on synthetic StateFrames
//   1) DisableTimeout: the Disable phase never leaves Operation Enabled and times out
//   2) start(disabled): an explicitly disabled actuator takes no part in any phase
//   3) cancel(): cancelling mid way leaves the documented end state, InProgress kept and neither
//      active nor succeeded
//   4) The diagnostic accessors after a failure (current_phase, failed_phase, failed_*_snapshot)
// Method: the control word mode step() returns tells which phase is running, and the next rx
//   (status word, velocity) is fed as a hand would send it, the make_rx and mode adaptive rx
//   pattern of homing_sequence_test

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include <aidin_hand2/types/description.hpp>  // kActuatorCount

#include "hand_core/comms/canfd/protocol.hpp"
#include "hand_core/comms/state_machine/cia402.hpp"
#include "hand_core/comms/state_machine/homing_sequence.hpp"

namespace
{

int g_failures = 0;
void check(bool ok, const char* what)
{
  if (!ok) { std::printf("FAIL: %s\n", what); ++g_failures; }
}

using aidin_hand2::HomingSequence;
using aidin_hand2::HomingOutcome;
using aidin_hand2::HomingPhase;
using aidin_hand2::ControlWordMode;
using aidin_hand2::kActuatorCount;
namespace canfd = aidin_hand2::canfd;

// CiA402 state bits, pinned as in homing_sequence_test
constexpr std::uint16_t kEnabled    = aidin_hand2::status_word::kReadyToSwitchOn |
                                      aidin_hand2::status_word::kSwitchedOn |
                                      aidin_hand2::status_word::kOperationEnabled;   // 0x07
constexpr std::uint16_t kSwitchedOn = aidin_hand2::status_word::kReadyToSwitchOn |
                                      aidin_hand2::status_word::kSwitchedOn;         // 0x03
constexpr std::uint16_t kAttained   = aidin_hand2::status_word::kHomingAttained;    // bit12

canfd::StateFrames make_rx(std::uint16_t status_word, std::int32_t velocity)
{
  canfd::StateFrames rx{};
  for (std::size_t i = 0; i < kActuatorCount; ++i) {
    rx.status_word[i]     = status_word;
    rx.actual_velocity[i] = velocity;
  }
  return rx;
}

// A healthy actuator's next status word by mode, the success policy of homing_sequence_test:
// SwitchOn (Disable) leaves Operation Enabled, Homing (SetHome) attains after 3 cycles
std::uint16_t live_status_for(ControlWordMode mode, int& trigger_cycle)
{
  if (mode == ControlWordMode::SwitchOn) return kSwitchedOn;
  if (mode == ControlWordMode::Homing) {
    ++trigger_cycle;
    return (trigger_cycle >= 3) ? (kEnabled | kAttained) : kEnabled;
  }
  trigger_cycle = 0;  // reset between triggers, so the next 0 to 1 edge is made again
  return kEnabled;
}

int count_problem(const HomingSequence& seq)
{
  int n = 0;
  for (std::size_t i = 0; i < kActuatorCount; ++i) n += seq.failed_actuators()[i] ? 1 : 0;
  return n;
}

}  // namespace

int main()
{
  // (1) DisableTimeout: every actuator stays Operation Enabled in Disable, so
  //     no_present_operation_enabled never holds and the phase times out
  //     (4) The accessors are checked at that failure too
  {
    HomingSequence seq; seq.start();
    canfd::CommandFrames out{};
    canfd::StateFrames rx = make_rx(kEnabled, 0);
    bool reached_disable = false;
    int guard = 0;
    while (seq.is_active() && guard++ < 12000) {
      const ControlWordMode mode = seq.step(rx, out);
      if (mode == ControlWordMode::SwitchOn) reached_disable = true;
      // Operation Enabled in every phase, so Disable can never complete
      rx = make_rx(kEnabled, 0);
    }
    check(reached_disable, "DisableTimeout: the Disable phase was reached");
    check(!seq.is_active(), "DisableTimeout: ended");
    check(!seq.succeeded() && seq.outcome() == HomingOutcome::DisableTimeout, "DisableTimeout: DisableTimeout outcome");
    // Every actuator that stayed Operation Enabled is the cause
    check(count_problem(seq) == (int)kActuatorCount, "DisableTimeout: every actuator failed");

    // (4) The accessors
    check(seq.current_phase() == HomingPhase::Disable, "accessors: current_phase is Disable at the failure");
    check(seq.failed_phase() == HomingPhase::Disable, "accessors: failed_phase is Disable");
    check(std::strcmp(aidin_hand2::homing_phase_label(seq.failed_phase()), "(2/6) Disable") == 0,
          "accessors: the label of the failed phase");
    check((seq.failed_status_snapshot()[0] & aidin_hand2::status_word::kOperationEnabled) != 0,
          "accessors: failed_status_snapshot keeps the Operation Enabled it saw");
  }

  // (2) An explicit disabled mask on 2 and 5: those two report kEnabled throughout, yet take no
  //     part. present_ has no public accessor, so the exclusion is checked through the push effort,
  //     which fill_homing_command never sends to an actuator not taking part
  {
    std::array<bool, kActuatorCount> disabled{};
    disabled[2] = true;
    disabled[5] = true;

    HomingSequence seq; seq.start(disabled);
    canfd::CommandFrames out{};
    canfd::StateFrames rx = make_rx(kEnabled, 0);
    int trigger_cycle = 0, guard = 0;
    bool disabled_ever_got_effort = false;  // false when excluded
    bool live_saw_push_effort     = false;  // a healthy actuator sees the push effort
    while (seq.is_active() && guard++ < 12000) {
      const ControlWordMode mode = seq.step(rx, out);
      if (out.target_effort[2] != 0 || out.target_effort[5] != 0) disabled_ever_got_effort = true;
      if (out.target_effort[0] != 0) live_saw_push_effort = true;  // actuator 0 is healthy
      const std::uint16_t live = live_status_for(mode, trigger_cycle);
      rx = make_rx(live, 0);
      rx.status_word[2] = kEnabled;
      rx.status_word[5] = kEnabled;
      for (std::size_t i = 0; i < kActuatorCount; ++i) rx.actual_position[i] = out.target_position[i];
    }
    check(!seq.is_active() && seq.succeeded() && seq.outcome() == HomingOutcome::Succeeded,
          "disabled mask: Succeeded with the rest");
    check(!disabled_ever_got_effort, "disabled mask: a disabled actuator is never sent effort");
    check(live_saw_push_effort, "disabled mask: a healthy actuator sees the push effort");
    check(count_problem(seq) == 0, "disabled mask: no failed actuator on success");
  }

  // (3) cancel(): inactive at once, the outcome stays InProgress and is no success
  {
    HomingSequence seq; seq.start();
    canfd::CommandFrames out{};
    const canfd::StateFrames rx = make_rx(kEnabled, 0);
    for (int i = 0; i < 10; ++i) seq.step(rx, out);  // a few cycles, inside the enable window
    check(seq.is_active(), "cancel: active before");
    seq.cancel();
    check(!seq.is_active(), "cancel: inactive after");
    check(!seq.succeeded(), "cancel: not succeeded");
    check(seq.outcome() == HomingOutcome::InProgress, "cancel: the outcome stays InProgress");
    check(count_problem(seq) == 0, "cancel: no failed actuator");
  }

  if (g_failures == 0) std::printf("homing_sequence_extra_test: PASS\n");
  return g_failures;
}
