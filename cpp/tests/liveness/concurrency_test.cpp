// Lifecycle calls on one hand from several threads at once, on the mock transport

#include <sys/wait.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <string>
#include <thread>

#include <aidin_hand2/hand/hand.hpp>
#include <aidin_hand2/hand/hand_manager.hpp>
#include <aidin_hand2/logging/logging.hpp>
#include <aidin_hand2/types/config.hpp>
#include <aidin_hand2/types/diagnostics.hpp>
#include <aidin_hand2/types/error.hpp>

#include "hand_core/hand_core.hpp"
#include "tests/liveness/mock_transport.hpp"

namespace aidin_hand2::test
{

// Direct access to the core's lifecycle for the single-writer check
struct HandCoreTestPeer {
  static void set_observed(HandCore& core, HandLifecycle lifecycle) { core.lifecycle_.store(lifecycle); }
  static void transition_to(HandCore& core, HandLifecycle next) { core.transition_to(next); }
};

}  // namespace aidin_hand2::test

namespace
{

using namespace aidin_hand2;
using Clock = std::chrono::steady_clock;

int g_failures = 0;
void check(bool ok, const char* what)
{
  if (!ok) {
    std::printf("FAIL: %s\n", what);
    std::fflush(stdout);
    ++g_failures;
  }
}

HandConfig make_config()
{
  HandConfig config{"mock0", HandSide::Left, HandModel::Gen2};
  config.auto_home = false;
  return config;
}

double elapsed_ms(Clock::time_point start)
{
  return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

// 0 = the call returned, otherwise the code it threw
std::uint16_t code_of(const std::function<void()>& call, std::string* message = nullptr)
{
  try {
    call();
  } catch (const Exception& error) {
    if (message != nullptr) *message = error.what();
    return error.code() == 0 ? 1 : error.code();
  }
  return 0;
}

// Runs one scenario in a forked child, whose exit code is its failure count
// A hang past budget_seconds or a signal counts as one failure
void run_isolated(const char* name, void (*scenario)(), int budget_seconds = 20)
{
  std::fflush(stdout);
  const pid_t child = fork();
  if (child == 0) {
    g_failures = 0;
    alarm(static_cast<unsigned>(budget_seconds));
    scenario();
    std::fflush(stdout);
    std::_Exit(g_failures > 255 ? 255 : g_failures);
  }
  int status = 0;
  waitpid(child, &status, 0);
  if (WIFSIGNALED(status)) {
    std::printf("FAIL: %s ended by signal %d%s\n", name, WTERMSIG(status),
                WTERMSIG(status) == SIGALRM ? " (hung)" : "");
    ++g_failures;
  } else if (WEXITSTATUS(status) != 0) {
    std::printf("FAIL: %s (%d checks)\n", name, WEXITSTATUS(status));
    g_failures += WEXITSTATUS(status);
  } else {
    std::printf("  ok: %s\n", name);
  }
}

// A. Two connect() at once
void scenario_concurrent_connect()
{
  mock::set_mode(mock::Mode::Drives);
  HandManager manager;
  Hand hand = manager.create(make_config());

  std::atomic<bool> go{false};
  std::uint16_t first = 0;
  std::uint16_t second = 0;
  std::thread other([&] {
    while (!go.load()) {}
    second = code_of([&] { hand.connect(); });
  });
  go.store(true);
  first = code_of([&] { hand.connect(); });
  other.join();

  check(first == 0, "A: first connect() succeeds");
  check(second == 0, "A: overlapping connect() succeeds too, already connected");
  check(hand.get_lifecycle() == HandLifecycle::Connected, "A: the hand is Connected");
  manager.destroy(hand);
}

// B. disconnect() while run() waits for the enable
void scenario_disconnect_during_run()
{
  mock::set_mode(mock::Mode::Drives);
  mock::set_drives_enable(false);
  HandManager manager;
  Hand hand = manager.create(make_config());
  check(code_of([&] { hand.connect(); }) == 0, "B: precondition, connect() succeeds");

  std::uint16_t run_code = 0;
  std::string run_message;
  double run_returned_ms = 0.0;
  const Clock::time_point start = Clock::now();
  std::thread runner([&] {
    run_code = code_of([&] { hand.run(); }, &run_message);
    run_returned_ms = elapsed_ms(start);
  });
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  const std::uint16_t disconnect_code = code_of([&] { hand.disconnect(); });
  const double disconnect_returned_ms = elapsed_ms(start);
  runner.join();

  check(disconnect_code == 0, "B: disconnect() succeeds");
  check(run_code == 0, "B: the interrupted run() returns without an exception");
  check(run_returned_ms < disconnect_returned_ms + 500.0, "B: run() returns soon after disconnect()");
  check(hand.get_lifecycle() == HandLifecycle::Disconnected, "B: the hand is Disconnected");

  mock::set_drives_enable(true);
  check(code_of([&] { hand.connect(); }) == 0, "B: connect() works again afterwards");
  manager.destroy(hand);
}

// C. destroy() and disconnect() at once, repeated with a shifting overlap
void scenario_destroy_during_disconnect()
{
  mock::set_mode(mock::Mode::Drives);
  for (int round = 0; round < 20; ++round) {
    HandManager manager;
    Hand hand = manager.create(make_config());
    if (code_of([&] { hand.connect(); }) != 0) {
      check(false, "C: precondition, connect() succeeds");
      return;
    }
    std::atomic<bool> go{false};
    std::thread other([&] {
      while (!go.load()) {}
      (void)code_of([&] { hand.disconnect(); });
    });
    go.store(true);
    std::this_thread::sleep_for(std::chrono::microseconds(50 * round));
    manager.destroy(hand);
    other.join();
  }
}

// D. stop() during home()
void scenario_stop_during_home()
{
  mock::set_mode(mock::Mode::Drives);
  HandManager manager;
  Hand hand = manager.create(make_config());
  check(code_of([&] { hand.connect(); }) == 0, "D: precondition, connect() succeeds");
  std::atomic<bool> interrupt_logged{false};
  set_log_callback([&](const LogRecord& record) {
    if (record.level == LogLevel::Info && record.message == "home hand interrupted by a stop request") {
      interrupt_logged.store(true);
    }
  });

  std::uint16_t home_code = 0;
  std::string home_message;
  double home_returned_ms = 0.0;
  const Clock::time_point start = Clock::now();
  std::thread homer([&] {
    home_code = code_of([&] { hand.home(); }, &home_message);
    home_returned_ms = elapsed_ms(start);
  });
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  const Clock::time_point stop_start = Clock::now();
  const std::uint16_t stop_code = code_of([&] { hand.stop(); });
  const double stop_ms = elapsed_ms(stop_start);
  homer.join();

  check(stop_code == 0, "D: stop() succeeds");
  check(stop_ms < 1000.0, "D: stop() is not held up by home()");
  check(home_code == 0, "D: the interrupted home() returns without an exception");
  check(home_returned_ms < 300.0 + stop_ms + 100.0, "D: home() returns soon after stop()");
  check(hand.get_lifecycle() == HandLifecycle::Connected, "D: the hand is Connected");
  Diagnostics diagnostics(hand.get_description());
  hand.get_diagnostics(diagnostics);
  check(diagnostics.homing_state != HomingState::Succeeded, "D: with no home position");
  check(interrupt_logged.load(), "D: the interrupt is logged as home hand interrupted by a stop request");
  set_log_callback(nullptr);
  manager.destroy(hand);
}

// F. disconnect() while connect() waits for a silent hand
void scenario_disconnect_during_connect()
{
  mock::set_mode(mock::Mode::Silence);
  HandManager manager;
  Hand hand = manager.create(make_config());

  std::uint16_t connect_code = 0;
  double connect_returned_ms = 0.0;
  const Clock::time_point start = Clock::now();
  std::thread connector([&] {
    connect_code = code_of([&] { hand.connect(); });
    connect_returned_ms = elapsed_ms(start);
  });
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  const std::uint16_t disconnect_code = code_of([&] { hand.disconnect(); });
  connector.join();

  check(disconnect_code == 0, "F: disconnect() succeeds");
  check(connect_code == 0, "F: the interrupted connect() returns without an exception");
  check(connect_returned_ms < 1000.0, "F: connect() returns soon after disconnect(), not after its 10 s");
  check(hand.get_lifecycle() == HandLifecycle::Disconnected, "F: the hand is Disconnected");
  manager.destroy(hand);
}

// G. stop() while clear_fault() reconnects a faulted hand, the fault keeping its cause
void scenario_stop_during_clear_fault()
{
  mock::set_mode(mock::Mode::Drives);
  HandManager manager;
  Hand hand = manager.create(make_config());
  check(code_of([&] { hand.connect(); }) == 0, "G: precondition, connect() succeeds");
  check(code_of([&] { hand.run(); }) == 0, "G: precondition, run() succeeds");
  mock::set_frames(0);
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  check(hand.get_lifecycle() == HandLifecycle::Faulted, "G: precondition, the silent hand is Faulted");

  std::uint16_t clear_code = 0;
  std::thread clearer([&] { clear_code = code_of([&] { hand.clear_fault(); }); });
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  (void)code_of([&] { hand.stop(); });
  clearer.join();

  Diagnostics diagnostics(hand.get_description());
  hand.get_diagnostics(diagnostics);
  check(clear_code == 0, "G: the interrupted clear_fault() returns without an exception");
  check(diagnostics.lifecycle == HandLifecycle::Faulted, "G: the hand stays Faulted");
  check(diagnostics.error_code == error_code::kReceiveLost, "G: with the cause it had before, E403");
  manager.destroy(hand);
}

// H. stop() while run() homes first
void scenario_stop_during_auto_home()
{
  mock::set_mode(mock::Mode::Drives);
  HandConfig config = make_config();
  config.auto_home = true;
  HandManager manager;
  Hand hand = manager.create(config);
  check(code_of([&] { hand.connect(); }) == 0, "H: precondition, connect() succeeds");
  std::atomic<bool> interrupt_logged{false};
  set_log_callback([&](const LogRecord& record) {
    if (record.level == LogLevel::Info && record.message == "run hand interrupted by a stop request") {
      interrupt_logged.store(true);
    }
  });

  std::uint16_t run_code = 0;
  std::thread runner([&] { run_code = code_of([&] { hand.run(); }); });
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  (void)code_of([&] { hand.stop(); });
  runner.join();

  check(run_code == 0, "H: the interrupted run() returns without an exception");
  check(hand.get_lifecycle() == HandLifecycle::Connected, "H: the hand is Connected");
  check(interrupt_logged.load(), "H: the interrupt is logged as run hand interrupted by a stop request");
  set_log_callback(nullptr);
  manager.destroy(hand);
}

// E. The user thread does not overwrite an observed Faulted
void scenario_faulted_not_overwritten()
{
  HandCore core(make_config());
  test::HandCoreTestPeer::set_observed(core, HandLifecycle::Faulted);
  test::HandCoreTestPeer::transition_to(core, HandLifecycle::Running);
  check(core.lifecycle() == HandLifecycle::Faulted, "E: still Faulted after transition_to()");
}

}  // namespace

int main()
{
  run_isolated("A concurrent connect", scenario_concurrent_connect);
  run_isolated("B disconnect during run", scenario_disconnect_during_run);
  run_isolated("C destroy during disconnect", scenario_destroy_during_disconnect, 60);
  run_isolated("D stop during home", scenario_stop_during_home);
  run_isolated("E faulted not overwritten", scenario_faulted_not_overwritten);
  run_isolated("F disconnect during connect", scenario_disconnect_during_connect);
  run_isolated("G stop during clear_fault", scenario_stop_during_clear_fault);
  run_isolated("H stop during auto home", scenario_stop_during_auto_home);

  if (g_failures == 0) {
    std::printf("concurrency_test: PASS\n");
  }
  return g_failures > 255 ? 255 : g_failures;
}
