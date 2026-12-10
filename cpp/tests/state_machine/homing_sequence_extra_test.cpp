// HomingSequence paths homing_sequence_test does not cover
// DisableTimeout, a disabled mask, cancel() and the accessors after a failure

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "hand_core/comms/canfd/protocol.hpp"
#include "hand_core/comms/state_machine/cia402.hpp"
#include "hand_core/comms/state_machine/homing_sequence.hpp"
#include "types/capacity.hpp"  // kActuatorCount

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

// Status words the synthetic hand reports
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

// A healthy actuator's next status word for the mode step() returned
std::uint16_t live_status_for(ControlWordMode mode, int& trigger_cycle)
{
  if (mode == ControlWordMode::SwitchOn) return kSwitchedOn;
  if (mode == ControlWordMode::Homing) {
    ++trigger_cycle;
    return (trigger_cycle >= 3) ? (kEnabled | kAttained) : kEnabled;
  }
  trigger_cycle = 0;  // each SetHome entry gets a fresh 0 to 1 edge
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
  // DisableTimeout: every actuator stays Operation Enabled through Disable
  {
    HomingSequence seq; seq.start();
    canfd::CommandFrames out{};
    canfd::StateFrames rx = make_rx(kEnabled, 0);
    bool reached_disable = false;
    int guard = 0;
    while (seq.is_active() && guard++ < 12000) {
      const ControlWordMode mode = seq.step(rx, out);
      if (mode == ControlWordMode::SwitchOn) reached_disable = true;
      // Operation Enabled in every phase, Disable included
      rx = make_rx(kEnabled, 0);
    }
    check(reached_disable, "DisableTimeout: the Disable phase was reached");
    check(!seq.is_active(), "DisableTimeout: ended");
    check(!seq.succeeded() && seq.outcome() == HomingOutcome::DisableTimeout, "DisableTimeout: DisableTimeout outcome");
    // Every actuator that stayed Operation Enabled is the cause
    check(count_problem(seq) == (int)kActuatorCount, "DisableTimeout: every actuator failed");

    // Accessors after the failure
    check(seq.current_phase() == HomingPhase::Disable, "accessors: current_phase is Disable at the failure");
    check(seq.failed_phase() == HomingPhase::Disable, "accessors: failed_phase is Disable");
    check(std::strcmp(aidin_hand2::homing_phase_label(seq.failed_phase()), "(2/6) Disable") == 0,
          "accessors: the label of the failed phase");
  }

  // Disabled mask: the disabled actuators report enabled but never get effort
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

  // cancel(): inactive at once, the outcome stays InProgress and is no success
  {
    HomingSequence seq; seq.start();
    canfd::CommandFrames out{};
    const canfd::StateFrames rx = make_rx(kEnabled, 0);
    for (int i = 0; i < 10; ++i) seq.step(rx, out);  // a few cycles, before any timeout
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
