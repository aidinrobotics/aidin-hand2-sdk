// Purpose: three safety regression guards, black box on the host
//   (a) Mask: an active actuator not in the disabled set whose status word reads not enabled, or
//       whose error code is set, is masked; CSP holds the measured position instead of the
//       target and CST sends 0 torque
//   (b) No FK NaN: an unreachable or implausible encoder count that makes FK return NaN does not
//       leak that NaN into the joint state the controllers seed from
//   (c) Error during homing: an actuator that took part as present and enabled and reports a
//       homing error (bit13) at the trigger fails homing with HomingError and is named the cause
// Not device in the loop, HandCore is constructed only and HomingSequence runs on made-up
// StateFrames

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>

#include <aidin_hand2/hand/hand_kinematics.hpp>  // public FK, to show the NaN
#include <aidin_hand2/types/command.hpp>
#include <aidin_hand2/types/config.hpp>

#include "hand_core/comms/canfd/protocol.hpp"
#include "hand_core/comms/state_machine/cia402.hpp"
#include "hand_core/comms/state_machine/homing_sequence.hpp"
#include "hand_core/hand_core.hpp"

using namespace aidin_hand2;

namespace aidin_hand2::test
{
// Reaches the private conversion, a friend in hand_core.hpp
struct HandCoreTestPeer {
  static canfd::CommandFrames command_to_frames(
      HandCore& core, const HandCommand& command, const HandState& state,
      const ActuatorStatus& status, const ControllerConfig& config = ControllerConfig{})
  {
    return core.command_to_frames(command, config, state, status);
  }
  static void fill_joint_state(HandCore& core, HandState& state)
  {
    core.fill_joint_state(state);
  }
};
}  // namespace aidin_hand2::test

namespace
{
using test::HandCoreTestPeer;

int g_failures = 0;

void check(bool ok, const char* what)
{
  if (!ok) { std::printf("  FAIL: %s\n", what); ++g_failures; }
}

HandConfig make_config()
{
  // Constructed only, never opened; Right has the identity CAN index order
  return HandConfig{"can0", HandSide::Right, HandModel::Gen2};
}

HandState healthy_state()
{
  return HandState{};
}

// Every actuator enabled with no error code
ActuatorStatus all_enabled_status()
{
  ActuatorStatus status{};
  status.enabled.fill(true);
  return status;
}

// (a) An active actuator not in the disabled set, with an error code or not enabled, is masked
// ActuatorStatus is the decoded status word (enabled) and error code, and command_to_frames reads
// it directly: not enabled is enabled[i] false, an error is error_code[i] other than None
void test_fault_mask_defends_active_actuator(HandCore& core)
{
  constexpr std::size_t kFaulted    = 3;     // error code set, still enabled
  constexpr std::size_t kNotEnabled = 6;     // status word not enabled
  constexpr std::size_t kHealthy    = 0;     // control, follows the command
  constexpr std::int32_t kHoldA     = 1234;  // measured position of the faulted actuator
  constexpr std::int32_t kHoldB     = 777;   // measured position of the actuator not enabled
  constexpr std::int32_t kTarget    = 5000;  // commanded target

  // CSP (ActuatorPositionCommand): faulted and not enabled hold the measured position
  {
    HandState state = healthy_state();
    state.actuators.position_count[kFaulted]    = static_cast<double>(kHoldA);
    state.actuators.position_count[kNotEnabled] = static_cast<double>(kHoldB);
    ActuatorStatus status = all_enabled_status();
    status.error_code[kFaulted] = ActuatorErrorCode::OverCurrentError;
    status.enabled[kNotEnabled] = false;

    HandCommand command{};
    ActuatorPositionCommand actuator_position{};
    actuator_position.target.fill(static_cast<double>(kTarget));
    command.controller = actuator_position;
    command.max_effort_pct.fill(500.0);

    const auto frames = HandCoreTestPeer::command_to_frames(core, command, state, status);

    // A faulted active actuator is never driven to the commanded target
    check(frames.target_position[kFaulted] != kTarget,
          "CSP: faulted actuator NOT driven with commanded value");
    check(frames.target_position[kFaulted] == kHoldA,
          "CSP: faulted actuator holds actual position");
    check(frames.target_position[kNotEnabled] != kTarget,
          "CSP: not-enabled actuator NOT driven with commanded value");
    check(frames.target_position[kNotEnabled] == kHoldB,
          "CSP: not-enabled actuator holds actual position");
    // The mask is per actuator, a healthy one follows the target
    check(frames.target_position[kHealthy] == kTarget,
          "CSP: healthy actuator follows commanded value");
    check(status.error_code[kFaulted] != ActuatorErrorCode::None,
          "ActuatorStatus reflects the error code");
    check(!status.enabled[kNotEnabled],
          "ActuatorStatus reflects the not-enabled state");
  }

  // CST (ActuatorEffortCommand): faulted and not enabled get 0 torque, a healthy one the target
  {
    HandState state = healthy_state();
    ActuatorStatus status = all_enabled_status();
    status.error_code[kFaulted] = ActuatorErrorCode::HallSensorError;
    status.enabled[kNotEnabled] = false;

    HandCommand command{};
    ActuatorEffortCommand actuator_effort{};
    actuator_effort.target.fill(300.0);
    command.controller = actuator_effort;
    command.max_effort_pct.fill(500.0);

    const auto frames = HandCoreTestPeer::command_to_frames(core, command, state, status);

    check(frames.target_effort[kFaulted] == 0,   "CST: faulted actuator zero torque");
    check(frames.target_effort[kNotEnabled] == 0, "CST: not-enabled actuator zero torque");
    check(frames.target_effort[kHealthy] == 300,  "CST: healthy actuator follows commanded torque");
  }

  // JointImpedance (CST): faulted gets 0 even where the impedance law gives a torque
  {
    // Every joint at 20 deg, far from target 0, a large torque at the default stiffness
    std::array<double, kActiveJointCount> bent{};
    bent.fill(20.0 * 3.14159265358979323846 / 180.0);
    const std::array<int, kActuatorCount> count = ik_joint_to_actuator(HandModel::Gen2, bent);
    HandState state = healthy_state();
    for (std::size_t i = 0; i < kActuatorCount; ++i) state.actuators.position_count[i] = count[i];
    HandCoreTestPeer::fill_joint_state(core, state);
    ActuatorStatus status = all_enabled_status();
    status.error_code[kFaulted] = ActuatorErrorCode::FollowingError;

    HandCommand command{};
    JointImpedanceCommand impedance{};
    impedance.target.fill(0.0);
    command.controller = impedance;
    command.max_effort_pct.fill(30000.0);

    const auto frames = HandCoreTestPeer::command_to_frames(core, command, state, status);
    check(frames.target_effort[kFaulted] == 0,
          "JointImpedance: faulted actuator masked to zero torque");
  }
}

// (b) A bad encoder count does not carry an FK NaN into the joint state
void test_fk_nan_does_not_propagate()
{
  // This encoder count does make the public FK return NaN, the hazard the guard defends against
  constexpr int kImplausibleEncoder = 1000000;  // unreachable, thumb and finger FK not finite
  std::array<int, kActuatorCount> encoder{};
  encoder.fill(kImplausibleEncoder);
  const auto fk_joints = aidin_hand2::fk_actuator_to_joint(HandModel::Gen2, encoder);
  bool fk_has_nonfinite = false;
  for (double value : fk_joints) if (!std::isfinite(value)) fk_has_nonfinite = true;
  check(fk_has_nonfinite, "public FK produces non-finite for implausible encoder (hazard is real)");

  // HandCore::fill_joint_state keeps that NaN out of the joint state, holding the last valid angle
  HandCore core(make_config());
  HandState state = healthy_state();
  for (std::size_t i = 0; i < kActuatorCount; ++i)
    state.actuators.position_count[i] = static_cast<double>(kImplausibleEncoder);
  HandCoreTestPeer::fill_joint_state(core, state);

  bool all_finite = true;
  for (std::size_t i = 0; i < kJointCount; ++i)
    if (!std::isfinite(state.joints.position_rad[i])) all_finite = false;
  check(all_finite, "fill_joint_state: FK NaN does NOT reach joint state");

  // A good count gives finite angles, then a NaN count keeps the last valid ones, no jump to 0
  {
    HandState good = healthy_state();
    good.actuators.position_count.fill(20000.0);  // reachable, finite angles
    HandCoreTestPeer::fill_joint_state(core, good);
    std::array<double, kJointCount> last_valid = good.joints.position_rad;
    bool good_finite = true;
    for (double v : last_valid) if (!std::isfinite(v)) good_finite = false;
    check(good_finite, "fill_joint_state: reachable encoder gives finite joints");

    HandState bad = healthy_state();
    bad.actuators.position_count.fill(static_cast<double>(kImplausibleEncoder));
    HandCoreTestPeer::fill_joint_state(core, bad);
    bool bad_finite = true;
    for (double v : bad.joints.position_rad) if (!std::isfinite(v)) bad_finite = false;
    check(bad_finite, "fill_joint_state: FK NaN after valid frame still finite (holds last valid)");
  }
}

// (c) A present actuator that reports an error during homing gives HomingError, not a silent home

namespace status_word_bits = aidin_hand2::status_word;
namespace canfd = aidin_hand2::canfd;

// CiA402 state bit patterns, the same as homing_sequence_test
constexpr std::uint16_t kEnabled    = status_word_bits::kReadyToSwitchOn |
                                      status_word_bits::kSwitchedOn |
                                      status_word_bits::kOperationEnabled;   // 0x07
constexpr std::uint16_t kSwitchedOn = status_word_bits::kReadyToSwitchOn |
                                      status_word_bits::kSwitchedOn;         // 0x03
constexpr std::uint16_t kAttained   = status_word_bits::kHomingAttained;    // bit12
constexpr std::uint16_t kHomingErr  = status_word_bits::kHomingError;       // bit13

canfd::StateFrames make_rx(std::uint16_t status_word_value)
{
  canfd::StateFrames rx{};
  for (std::size_t i = 0; i < kActuatorCount; ++i) rx.status_word[i] = status_word_value;
  return rx;
}

void test_homing_present_but_faulted_actuator()
{
  constexpr std::size_t kFaulty = 5;  // present and enabled, then an error at the trigger

  HomingSequence seq;
  seq.start();  // nothing disabled, every actuator takes part

  canfd::CommandFrames out{};
  canfd::StateFrames rx = make_rx(kEnabled);
  int trigger_cycle = 0;
  int guard = 0;
  while (seq.is_active() && guard++ < 12000) {
    const ControlWordMode mode = seq.step(rx, out);
    std::uint16_t sw = kEnabled;
    if (mode == ControlWordMode::SwitchOn) {
      sw = kSwitchedOn;  // ClearDisable, out of Operation Enabled
    } else if (mode == ControlWordMode::Homing) {
      ++trigger_cycle;
      if (trigger_cycle >= 3) sw |= kAttained;  // a healthy actuator completes on the 0 to 1 edge
    } else {
      trigger_cycle = 0;
    }
    rx = make_rx(sw);
    // The faulty actuator joins enable, preload and clear as present, then reports bit13
    if (mode == ControlWordMode::Homing && trigger_cycle >= 3) {
      rx.status_word[kFaulty] = kEnabled | kHomingErr;  // present, then a homing error
    }
    for (std::size_t i = 0; i < kActuatorCount; ++i) rx.actual_position[i] = out.target_position[i];
  }

  check(!seq.is_active(), "homing fault: sequence terminated");
  check(!seq.succeeded(), "homing fault: NOT silently homed (succeeded == false)");
  check(seq.outcome() == HomingOutcome::HomingError, "homing fault: reports HomingError");
  check(seq.failed_actuators()[kFaulty],
        "homing fault: faulted actuator flagged as failure cause");
}

// An actuator held in fault through the whole enable window is excluded from present, and the rest
// home normally without it
void test_homing_never_enabled_actuator_excluded()
{
  constexpr std::size_t kDead = 8;
  HomingSequence seq;
  seq.start();

  canfd::CommandFrames out{};
  canfd::StateFrames rx = make_rx(kEnabled);
  rx.status_word[kDead] = status_word_bits::kFault;  // always fault, never Operation Enabled
  int trigger_cycle = 0;
  int guard = 0;
  while (seq.is_active() && guard++ < 12000) {
    const ControlWordMode mode = seq.step(rx, out);
    std::uint16_t live = kEnabled;
    if (mode == ControlWordMode::SwitchOn) {
      live = kSwitchedOn;
    } else if (mode == ControlWordMode::Homing) {
      ++trigger_cycle;
      if (trigger_cycle >= 3) live |= kAttained;
    } else {
      trigger_cycle = 0;
    }
    rx = make_rx(live);
    rx.status_word[kDead] = status_word_bits::kFault;  // always fault, excluded from present
    for (std::size_t i = 0; i < kActuatorCount; ++i) rx.actual_position[i] = out.target_position[i];
  }

  check(!seq.is_active(), "homing exclude: sequence terminated");
  check(seq.succeeded() && seq.outcome() == HomingOutcome::Succeeded,
        "homing exclude: rest homes despite one never-enabled actuator");
  check(!seq.failed_actuators()[kDead],
        "homing exclude: never-enabled actuator excluded (not a failure cause)");
}

}  // namespace

int main()
{
  HandCore core(make_config());

  test_fault_mask_defends_active_actuator(core);
  test_fk_nan_does_not_propagate();
  test_homing_present_but_faulted_actuator();
  test_homing_never_enabled_actuator_excluded();

  std::printf("fault_robustness_test: %s\n", g_failures == 0 ? "PASS" : "FAIL");
  return g_failures;
}
