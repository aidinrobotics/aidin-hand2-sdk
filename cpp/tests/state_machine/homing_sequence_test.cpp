// Purpose: the HomingSequence phase order (Enable, Disable, ReEnable, PushToHardStop,
//          SwitchToHomingMode, SetHome) and its success and failure verdicts, on synthetic
//          StateFrames with no transport or hardware
// Method: the control word mode step() returns tells which phase is running, and the next rx is
//         the one a hand would send in it. The timing constants and tests are pinned to
//         homing_sequence.cpp

#include <cstdint>
#include <cstdio>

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
using aidin_hand2::ControlWordMode;
using aidin_hand2::kActuatorCount;
namespace canfd = aidin_hand2::canfd;

// CiA402 state bits: enabled is Ready, SwitchedOn and OperationEnabled, switched on lacks bit2
constexpr std::uint16_t kEnabled    = aidin_hand2::status_word::kReadyToSwitchOn |
                                      aidin_hand2::status_word::kSwitchedOn |
                                      aidin_hand2::status_word::kOperationEnabled;   // 0x07
constexpr std::uint16_t kSwitchedOn = aidin_hand2::status_word::kReadyToSwitchOn |
                                      aidin_hand2::status_word::kSwitchedOn;         // 0x03
constexpr std::uint16_t kAttained   = aidin_hand2::status_word::kHomingAttained;    // bit12
constexpr std::uint16_t kHomingErr  = aidin_hand2::status_word::kHomingError;       // bit13

canfd::StateFrames make_rx(std::uint16_t status_word, std::int32_t velocity)
{
  canfd::StateFrames rx{};
  for (std::size_t i = 0; i < kActuatorCount; ++i) {
    rx.status_word[i]     = status_word;
    rx.actual_velocity[i] = velocity;
  }
  return rx;
}

// The status words fed during SetHome, by the number of SetHome cycles so far
enum class TriggerPolicy { Succeed, Timeout, Error };

// Drives the sequence with an adaptive rx: SwitchOn (Disable) gets Switched On, Homing (SetHome)
// gets bit12 or bit13 by policy, and every other mode gets enabled at rest
void drive(HomingSequence& seq, TriggerPolicy policy)
{
  canfd::CommandFrames out{};
  canfd::StateFrames rx = make_rx(kEnabled, 0);
  int trigger_cycle = 0, guard = 0;
  // Room for the time based enable window (2000), PushToHardStop (2000) and SwitchToHomingMode (1000)
  while (seq.is_active() && guard++ < 12000) {
    const ControlWordMode mode = seq.step(rx, out);
    if (mode == ControlWordMode::SwitchOn) {
      rx = make_rx(kSwitchedOn, 0);  // Disable: leave Operation Enabled
    } else if (mode == ControlWordMode::Homing) {
      ++trigger_cycle;
      std::uint16_t sw = kEnabled;  // bit12 starts at 0, homing in progress
      if (policy == TriggerPolicy::Succeed && trigger_cycle >= 3) sw |= kAttained;   // 0 to 1 edge
      if (policy == TriggerPolicy::Error   && trigger_cycle >= 3) sw |= kHomingErr;  // error after progress
      rx = make_rx(sw, 0);
    } else {
      rx = make_rx(kEnabled, 0);  // Enable, ReEnable, PushToHardStop, SwitchToHomingMode
    }
  }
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
  // start(): the initial state
  {
    HomingSequence seq;
    check(!seq.is_active(), "not active before start()");
    seq.start();
    check(seq.is_active(), "start() makes it active");
    check(seq.outcome() == HomingOutcome::InProgress, "start() gives InProgress");
    check(!seq.succeeded(), "start() is not a success");
  }

  // A full run: every phase passes and bit12 rises from 0 to 1, Succeeded
  {
    HomingSequence seq; seq.start();
    drive(seq, TriggerPolicy::Succeed);
    check(!seq.is_active(), "success: ended");
    check(seq.succeeded() && seq.outcome() == HomingOutcome::Succeeded, "success: Succeeded");
    check(count_problem(seq) == 0, "success: no failed actuator");
  }

  // One pass: the homing trigger is seen once, with no second origin. Backing off the hard stop
  // belongs to the hold command after homing, so the sequence ends on one origin
  {
    HomingSequence seq;
    seq.start();
    canfd::CommandFrames out{};
    canfd::StateFrames rx = make_rx(kEnabled, 0);
    int trigger_cycle = 0, guard = 0, homing_entries = 0;
    bool was_homing = false;
    while (seq.is_active() && guard++ < 12000) {
      const ControlWordMode mode = seq.step(rx, out);
      const bool now_homing = (mode == ControlWordMode::Homing);
      if (now_homing && !was_homing) ++homing_entries;
      was_homing = now_homing;
      if (mode == ControlWordMode::SwitchOn) {
        rx = make_rx(kSwitchedOn, 0);
      } else if (now_homing) {
        ++trigger_cycle;
        std::uint16_t sw = kEnabled;
        if (trigger_cycle >= 3) sw |= kAttained;  // bit12 0 to 1 edge
        rx = make_rx(sw, 0);
      } else {
        rx = make_rx(kEnabled, 0);
      }
    }
    check(!seq.is_active() && seq.succeeded(), "one pass: Succeeded");
    check(homing_entries == 1, "one pass: the homing trigger is seen once");
  }

  // Enable timeout: no actuator ever enabled, EnableTimeout naming every actuator
  {
    HomingSequence seq; seq.start();
    canfd::CommandFrames out{};
    const canfd::StateFrames not_enabled = make_rx(0, 0);
    int guard = 0;
    while (seq.is_active() && guard++ < 2100) seq.step(not_enabled, out);
    check(!seq.is_active(), "enable timeout: ended");
    check(seq.outcome() == HomingOutcome::EnableTimeout, "enable timeout: EnableTimeout");
    check(count_problem(seq) == (int)kActuatorCount, "enable timeout: every actuator failed");
  }

  // Every actuator not disabled has to enable: four of them (7 to 10) never do, so homing fails
  // in Enable naming exactly those four
  {
    HomingSequence seq; seq.start();
    const bool dead[kActuatorCount] = {false,false,false,false,false,false,false,
                                       true, true, true, true,
                                       false,false,false,false,false};
    canfd::CommandFrames out{};
    canfd::StateFrames rx = make_rx(kEnabled, 0);
    for (std::size_t i = 0; i < kActuatorCount; ++i) if (dead[i]) rx.status_word[i] = 0;
    int guard = 0;
    while (seq.is_active() && guard++ < 2100) seq.step(rx, out);
    check(!seq.is_active(), "dead actuators: ended");
    check(seq.outcome() == HomingOutcome::EnableTimeout, "dead actuators: EnableTimeout");
    bool named = true;
    for (std::size_t i = 0; i < kActuatorCount; ++i) named &= seq.failed_actuators()[i] == dead[i];
    check(named, "dead actuators: exactly the ones that never enabled are named");
  }

  // SetHome timeout: bit12 stays 0, only in progress, SetHomeTimeout
  {
    HomingSequence seq; seq.start();
    drive(seq, TriggerPolicy::Timeout);
    check(!seq.is_active(), "set home timeout: ended");
    check(!seq.succeeded() && seq.outcome() == HomingOutcome::SetHomeTimeout, "set home timeout: SetHomeTimeout");
    check(count_problem(seq) == (int)kActuatorCount, "set home timeout: every actuator that did not attain failed");
  }

  // Homing error: bit13 after the trigger, SetHomeError
  {
    HomingSequence seq; seq.start();
    drive(seq, TriggerPolicy::Error);
    check(!seq.is_active(), "homing error: ended");
    check(!seq.succeeded() && seq.outcome() == HomingOutcome::SetHomeError, "homing error: SetHomeError");
    check(count_problem(seq) == (int)kActuatorCount, "homing error: every actuator failed");
  }

  if (g_failures == 0) std::printf("homing_sequence: all passed\n");
  return g_failures == 0 ? 0 : 1;
}
