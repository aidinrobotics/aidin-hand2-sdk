// The messages HandCore returns for each failure, and the error code that goes with them
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <aidin_hand2/hand/hand_manager.hpp>
#include <aidin_hand2/logging/logging.hpp>
#include <aidin_hand2/types/config.hpp>

#include "hand_core/hand_core.hpp"
#include "types/status.hpp"

using namespace aidin_hand2;

namespace aidin_hand2::test
{
// Reaches the lifecycle, the fault cause, the pending stop and the private waits, a friend in
// hand_core.hpp
struct HandCoreTestPeer {
  static void set_lifecycle(HandCore& core, HandLifecycle requested, HandLifecycle observed)
  {
    core.requested_lifecycle_.store(requested);
    core.lifecycle_.store(observed);
  }
  // 0 = no cause recorded
  static void set_fault_cause(HandCore& core, std::uint16_t code) { core.fault_cause_ = {code, 0, 0}; }
  // Running with a command staged and no stop pending
  static void running(HandCore& core)
  {
    set_fault_cause(core, 0);
    core.stop_pending_.store(false);
    {
      std::lock_guard<std::mutex> lock(core.staging_mutex_);
      core.staging_command_.controller = ActuatorEffortTarget{};
    }
    set_lifecycle(core, HandLifecycle::Running, HandLifecycle::Running);
  }
  // Stands in for the RT loop: faults the hand with code once the call under test has reset the
  // command and is waiting on its stop
  static std::thread fault_unconfirmed_stop(HandCore& core, std::uint16_t code)
  {
    return std::thread([&core, code] {
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
      while (core.command_mode() != CommandMode::Idle || !core.stop_pending_.load()) {
        if (std::chrono::steady_clock::now() > deadline) return;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      core.fault_cause_ = {code, 0, 0};
      core.lifecycle_.store(HandLifecycle::Faulted);
    });
  }
  static Status enable_control(HandCore& core) { return core.enable_control(); }
  static Status wait_first_frame(HandCore& core)
  {
    return core.wait_first_frame("connect hand", core.requested_interrupt_epoch_.load());
  }
  // What destroy() raises first, so a call from another thread meets a destroy in progress
  static void set_destroying(HandCore& core) { core.request_destroy_.store(true); }
  // Back to Disconnected, so the destructor has nothing to stop
  static void disconnected(HandCore& core) { set_lifecycle(core, HandLifecycle::Disconnected, HandLifecycle::Disconnected); }
};
}  // namespace aidin_hand2::test

namespace
{

using Peer = test::HandCoreTestPeer;

int g_failures = 0;

void check(bool ok, const char* what)
{
  if (!ok) {
    std::printf("FAIL: %s\n", what);
    ++g_failures;
  }
}

// code is the number the error table gives the cause
void check_status(const Status& status, std::uint16_t code, const std::string& message, const char* what)
{
  if (status.code != code || status.message != message) {
    std::printf("FAIL: %s\n  got  E%u: %s\n  want E%u: %s\n", what, unsigned{status.code},
                status.message.c_str(), unsigned{code}, message.c_str());
    ++g_failures;
  }
}

HandConfig config_without_auto_home()
{
  HandConfig config{"aidin_no_if", HandSide::Left, HandModel::Gen2};
  config.auto_home = false;
  return config;
}

// A Faulted hand refuses run(), home() and set_tactile_bias() with the cause's number and words
void test_faulted_refuses()
{
  HandCore core(config_without_auto_home());
  Peer::set_lifecycle(core, HandLifecycle::Connected, HandLifecycle::Faulted);
  Peer::set_fault_cause(core, error_code::kReceiveLost);

  check_status(core.run(), 403, "cannot run hand: hand faulted (communication lost)",
               "run() on a hand faulted by a lost link");
  check_status(core.home(), 403, "cannot home hand: hand faulted (communication lost)",
               "home() on a hand faulted by a lost link");
  check_status(core.set_tactile_bias(), 403,
               "cannot set tactile bias: hand faulted (communication lost)",
               "set_tactile_bias() on a hand faulted by a lost link");

  // A Faulted with no cause recorded is an SDK bug, E902
  Peer::set_fault_cause(core, 0);
  check_status(core.run(), 902, "cannot run hand: hand faulted", "run() on a hand faulted with no cause");
  Peer::disconnected(core);
}

// A fault during the enable wait reports the fault, not a drive that did not follow
void test_fault_during_enable()
{
  HandCore core(config_without_auto_home());
  Peer::set_lifecycle(core, HandLifecycle::Connected, HandLifecycle::Faulted);
  Peer::set_fault_cause(core, error_code::kControlLoopTerminated);
  check_status(Peer::enable_control(core), 602,
               "cannot run hand: hand faulted (control loop terminated)",
               "loop failure during the enable wait");

  Peer::set_lifecycle(core, HandLifecycle::Connected, HandLifecycle::Faulted);
  Peer::set_fault_cause(core, error_code::kTransmitFailed);
  check_status(Peer::enable_control(core), 404,
               "cannot run hand: hand faulted (CAN TX failed)",
               "TX failure during the enable wait");
  Peer::disconnected(core);
}

// An unconfirmed stop faults the hand with E402 (link failing) or E505, a helper thread stands in
// for the RT loop that does it
void test_stop_not_confirmed()
{
  HandCore core(config_without_auto_home());
  const auto stop_with = [&core](std::uint16_t code) {
    Peer::running(core);
    std::thread rt = Peer::fault_unconfirmed_stop(core, code);
    const Status status = core.stop();
    rt.join();
    return status;
  };
  const auto disconnect_with = [&core](std::uint16_t code) {
    Peer::running(core);
    std::thread rt = Peer::fault_unconfirmed_stop(core, code);
    const Status status = core.disconnect();
    rt.join();
    return status;
  };

  check_status(stop_with(error_code::kQuickStopUnconfirmed), 402,
               "cannot stop hand: quick stop not confirmed (CAN communication failed)",
               "stop() without a live link");
  check_status(stop_with(error_code::kQuickStopTimeout), 505,
               "cannot stop hand: actuators did not reach quick stop within 1000 ms",
               "stop() with a live link");
  check_status(disconnect_with(error_code::kQuickStopUnconfirmed), 402,
               "cannot disconnect hand: quick stop not confirmed (CAN communication failed)",
               "disconnect() without a live link");
  check_status(disconnect_with(error_code::kQuickStopTimeout), 505,
               "cannot disconnect hand: actuators did not reach quick stop within 1000 ms",
               "disconnect() with a live link");
  check(core.lifecycle() == HandLifecycle::Disconnected, "disconnect() closes after an unconfirmed stop");
  Peer::disconnected(core);
}

void test_no_first_frame()
{
  HandCore core(config_without_auto_home());
  check_status(Peer::wait_first_frame(core), 401,
               "cannot connect hand: no data received from aidin_no_if within 10 s",
               "no frame within the connect wait");
}

// A destroyed hand refuses every call through its handle
void test_destroyed_handle()
{
  HandManager manager;
  Hand hand = manager.create(config_without_auto_home());
  manager.destroy(hand);
  try {
    hand.connect();
    check(false, "connect() on a destroyed hand throws");
  } catch (const Exception& error) {
    check(error.code() == 207, "destroyed hand is E207");
    check(std::string(error.what()) == "[left] [E207] cannot use hand: hand is destroyed", "destroyed hand message");
  }
}

// what() names the hand before the code, so a printed what() tells two hands apart
void test_side_in_what()
{
  HandManager manager;
  Hand hand = manager.create(config_without_auto_home());
  try {
    hand.run();
    check(false, "run() before connect() throws");
  } catch (const Exception& error) {
    check(std::string(error.what()) == "[left] [E202] cannot run hand: not connected", "refused call message");
  }
  try {
    hand.connect();
    check(false, "connect() on a missing interface throws");
  } catch (const Exception& error) {
    check(std::string(error.what()) == "[left] [E301] cannot connect hand: CAN interface 'aidin_no_if' not found",
          "interface failure message");
  }
  manager.destroy(hand);
}

// Anything other than an Exception becomes E901 with the call it escaped from
void test_unexpected_failure()
{
  try {
    guard_boundary(HandSide::Right, "run hand", []() -> void { throw std::runtime_error("boom"); });
    check(false, "an unexpected exception is rethrown");
  } catch (const Exception& error) {
    check(std::string(error.what()) == "[right] [E901] cannot run hand: unexpected failure (boom)",
          "unexpected failure message");
  }
}

// A call that meets a destroy in progress reads the same as one through a handle that outlived its core
void test_destroy_in_progress()
{
  HandCore core(config_without_auto_home());
  Peer::set_destroying(core);

  check_status(core.set_max_effort(std::vector<double>(16, 0.0)), 207,
               "cannot use hand: hand is destroyed", "set_max_effort() during destroy");
  check_status(core.set_controller_config(JointPositionConfig{}), 207,
               "cannot use hand: hand is destroyed", "set_controller_config(JointPositionConfig) during destroy");
  check_status(core.set_controller_config(JointImpedanceConfig(core.description())), 207,
               "cannot use hand: hand is destroyed", "set_controller_config(JointImpedanceConfig) during destroy");
  check_status(core.run(), 207, "cannot use hand: hand is destroyed", "run() during destroy");
  try {
    (void)core.diagnostics();
    check(false, "diagnostics() during destroy throws");
  } catch (const Exception& error) {
    check(std::string(error.what()) == "[left] [E207] cannot use hand: hand is destroyed",
          "diagnostics() during destroy message");
  }
}

// A thrown failure goes to the caller only, while a warning with no caller is logged with its side
void test_log_lines()
{
  std::vector<LogRecord> logged;
  set_log_callback([&logged](const LogRecord& record) { logged.push_back(record); });

  HandManager manager;
  Hand hand = manager.create(config_without_auto_home());
  manager.destroy(hand);
  try {
    hand.connect();
  } catch (const Exception&) {
  }
  HandConfig out_of_range = config_without_auto_home();
  out_of_range.disabled_actuators = {16};
  Hand second = manager.create(out_of_range);
  manager.destroy(second);
  set_log_callback(nullptr);

  bool thrown_logged = false;
  bool side_logged   = false;
  for (const LogRecord& record : logged) {
    if (record.code == error_code::kHandDestroyed) thrown_logged = true;
    if (record.logger == "aidin_hand2.left" &&
        record.message == "disabled_actuators: ignoring out-of-range index 16") {
      side_logged = true;
    }
  }
  check(!thrown_logged, "a thrown failure is not logged");
  check(side_logged, "create() logs the side of its config");
}

// A hand_model changed after the HandConfig constructor makes create() throw E103 and keep nothing,
// so the 16 exit slots of the process stay free for the hands that follow
void test_invalid_model_keeps_nothing()
{
  std::vector<LogRecord> logged;
  set_log_callback([&logged](const LogRecord& record) { logged.push_back(record); });

  HandManager manager;
  int refused = 0;
  std::string message;
  for (int attempt = 0; attempt < 17; ++attempt) {
    HandConfig config = config_without_auto_home();
    config.hand_model = static_cast<HandModel>(7);
    try {
      (void)manager.create(config);
    } catch (const Exception& error) {
      if (error.code() == error_code::kHandModelInvalid) ++refused;
      message = error.what();
    }
  }
  check(message == "[left] [E103] cannot create hand: hand_model must be HandModel::Gen2 or HandModel::Gen2B",
        "create() names itself and the side for an invalid hand_model");
  Hand hand = manager.create(config_without_auto_home());
  manager.destroy(hand);
  set_log_callback(nullptr);

  bool slot_missing = false;
  for (const LogRecord& record : logged) {
    if (record.message.find("too many hands") != std::string::npos) slot_missing = true;
  }
  check(refused == 17, "an invalid hand_model is refused with E103 every time");
  check(!slot_missing, "a refused create() keeps no exit slot");
}

}  // namespace

int main()
{
  test_faulted_refuses();
  test_fault_during_enable();
  test_stop_not_confirmed();
  test_no_first_frame();
  test_destroyed_handle();
  test_side_in_what();
  test_unexpected_failure();
  test_destroy_in_progress();
  test_log_lines();
  test_invalid_model_keeps_nothing();

  if (g_failures == 0) std::printf("failure_messages: all checks passed\n");
  return g_failures == 0 ? 0 : 1;
}
