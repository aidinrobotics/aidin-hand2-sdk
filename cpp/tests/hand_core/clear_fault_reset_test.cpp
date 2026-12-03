// Purpose: nothing staged or recorded before a fault outlives the way back, no hardware
//   (a) run() after clear_fault(): the control request starts from Idle, never from the command
//       staged before the fault
//   (b) disconnect() leaves Running and clears the staged command, also when the stop it waits on
//       is not confirmed
//   (c) connect() puts the last controller config back for the RT thread it starts
//   (d) a clear_fault() that cannot reopen leaves the hand Faulted with the cause of that failure,
//       rendered as what happened
//   (e) Diagnostics::error_code holds the cause while Faulted and is 0 otherwise
// No socket is opened: the interface name does not exist and clear_fault() always fails to reopen,
// while the lifecycle and the cause are set through the test peer

#include <chrono>
#include <cstdio>
#include <string>
#include <thread>
#include <variant>

#include <aidin_hand2/types/command.hpp>
#include <aidin_hand2/types/config.hpp>

#include "hand_core/hand_core.hpp"
#include "hand_core/lifecycle/action_check.hpp"

using namespace aidin_hand2;

namespace aidin_hand2::test
{
struct HandCoreTestPeer {
  static void force_faulted(HandCore& core, std::uint16_t code)
  {
    core.fault_cause_ = {code, 12, 0};
    core.lifecycle_.store(HandLifecycle::Faulted);
  }
  // disconnect() takes the stop branch when both the request and the observation are Running
  static void force_running(HandCore& core)
  {
    core.requested_lifecycle_.store(HandLifecycle::Running);
    core.lifecycle_.store(HandLifecycle::Running);
  }
  static void force_connected(HandCore& core)
  {
    core.requested_lifecycle_.store(HandLifecycle::Connected);
    core.lifecycle_.store(HandLifecycle::Connected);
  }
  static void stage_position_command(HandCore& core)
  {
    ActuatorPositionCommand command{};
    command.target.fill(0.5);
    core.staging_command_.controller = command;
    core.command_buffer_.write(core.staging_command_);
  }
  static const HandCommand& staged(HandCore& core) { return core.staging_command_; }
  static void republish(HandCore& core) { core.republish_staged(); }
  static bool read_config(HandCore& core, ControllerConfig& out)
  {
    return core.controller_config_buffer_.read(out);
  }
  // The control request run() makes, holding the measured pose
  static void request_control(HandCore& core) { core.request_control(true); }
  static bool hold_requested(HandCore& core) { return core.request_hold_.load(); }
  // Stands in for the RT loop: faults the hand with code once a stop is pending
  static std::thread fault_pending_stop(HandCore& core, std::uint16_t code)
  {
    return std::thread([&core, code] {
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
      while (!core.stop_pending_.load()) {
        if (std::chrono::steady_clock::now() > deadline) return;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      core.fault_cause_ = {code, 0, 0};
      core.lifecycle_.store(HandLifecycle::Faulted);
    });
  }
  static HandLifecycle lifecycle(HandCore& core) { return core.lifecycle_.load(); }
  static void disconnected(HandCore& core)
  {
    core.requested_lifecycle_.store(HandLifecycle::Disconnected);
    core.lifecycle_.store(HandLifecycle::Disconnected);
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

// A name that never opens, the premise of every clear_fault() below
HandConfig make_config()
{
  return HandConfig{"ah2_no_such_iface", HandSide::Right, HandModel::Gen2};
}

// (a) The control request of run() after clear_fault() starts from Idle
void test_control_request_starts_from_idle()
{
  HandCore core{make_config()};
  HandCoreTestPeer::stage_position_command(core);
  check(std::holds_alternative<ActuatorPositionCommand>(HandCoreTestPeer::staged(core).controller),
        "premise: a position command is staged");

  // Connected, where a successful clear_fault() ends, with the command from before the fault
  HandCoreTestPeer::force_connected(core);
  HandCoreTestPeer::request_control(core);

  check(std::holds_alternative<Idle>(HandCoreTestPeer::staged(core).controller),
        "the control request resets the staged command to Idle");
  check(HandCoreTestPeer::hold_requested(core), "the control request asks for the measured pose hold");
  HandCoreTestPeer::disconnected(core);
}

// (b) disconnect() from Running clears the staged command even when the stop is not confirmed
void test_disconnect_clears_staged_command()
{
  HandCore core{make_config()};
  HandCoreTestPeer::stage_position_command(core);
  HandCoreTestPeer::force_running(core);

  std::thread rt = HandCoreTestPeer::fault_pending_stop(core, error_code::kQuickStopTimeout);
  const Status result = core.disconnect();
  rt.join();

  check(result.code == error_code::kQuickStopTimeout, "premise: the stop is not confirmed, E505");
  check(std::holds_alternative<Idle>(HandCoreTestPeer::staged(core).controller),
        "disconnect() resets the staged command to Idle whether or not the stop is confirmed");
  check(HandCoreTestPeer::lifecycle(core) == HandLifecycle::Disconnected,
        "disconnect() closes after the unconfirmed stop");
}

// (c) connect() puts the last controller config back for the RT thread
// RealtimeBuffer hands a value over once, and each connect() starts an RT thread from the default
void test_connect_republishes_staged_config()
{
  HandCore core{make_config()};

  JointPositionConfig config{};
  config.cutoff_freq = 42.0;
  check(core.set_controller_config(config).ok(), "premise: the config is accepted");

  // As if the RT loop had read it once
  ControllerConfig consumed{};
  check(HandCoreTestPeer::read_config(core, consumed), "premise: the first read gets the value");
  check(!HandCoreTestPeer::read_config(core, consumed), "premise: the same value is not handed over twice");

  HandCoreTestPeer::republish(core);

  ControllerConfig after{};
  check(HandCoreTestPeer::read_config(core, after), "the republish connect() makes puts the staged config back");
  check(after.joint_position.cutoff_freq == 42.0, "the republished value is the last one set");
}

// (d) A failed clear_fault() leaves the hand Faulted with the cause of its own failure
void test_failed_clear_fault_records_its_cause()
{
  HandCore core{make_config()};
  HandCoreTestPeer::force_faulted(core, error_code::kTransmitFailed);

  const Status result = core.clear_fault();
  check(result.code == error_code::kInterfaceNotFound &&
            result.message == "cannot clear fault: CAN interface 'ah2_no_such_iface' not found",
        "premise: the interface does not exist, clear_fault() fails with E301");
  check(HandCoreTestPeer::lifecycle(core) == HandLifecycle::Faulted,
        "a failed clear_fault() stays Faulted, the retry is clear_fault() again");
  check(core.diagnostics().error_code == error_code::kInterfaceNotFound,
        "error_code is the cause of the failed clear_fault()");

  const std::string phrase = fault_phrase(core.diagnostics().error_code);
  check(phrase == "fault clear failed", "the phrase names the event that happened");
  check(phrase.find("communication lost") == std::string::npos, "no event that never happened is reported");

  const Status refused = core.run();
  check(refused.code == error_code::kInterfaceNotFound &&
            refused.message == "cannot run hand: hand faulted (fault clear failed)",
        "run() is refused with the cause of the failed clear_fault()");
  HandCoreTestPeer::disconnected(core);
}

// (e) error_code holds the cause only while Faulted
void test_error_code_follows_lifecycle()
{
  HandCore core{make_config()};
  check(core.diagnostics().error_code == 0, "0 before any fault");

  HandCoreTestPeer::force_faulted(core, error_code::kReceiveLost);
  check(core.diagnostics().error_code == 403, "receive lost is 403");

  HandCoreTestPeer::force_faulted(core, error_code::kControlLoopTerminated);
  check(core.diagnostics().error_code == 602, "loop terminated is 602");

  // A successful clear_fault() ends in Connected
  HandCoreTestPeer::force_connected(core);
  check(core.diagnostics().error_code == 0, "0 once out of Faulted");
  HandCoreTestPeer::disconnected(core);
}

}  // namespace

int main()
{
  std::printf("clear_fault_reset_test\n");
  test_control_request_starts_from_idle();
  test_disconnect_clears_staged_command();
  test_connect_republishes_staged_config();
  test_failed_clear_fault_records_its_cause();
  test_error_code_follows_lifecycle();
  if (g_failures != 0) {
    std::printf("  %d failure(s)\n", g_failures);
    return 1;
  }
  std::printf("  passed\n");
  return 0;
}
