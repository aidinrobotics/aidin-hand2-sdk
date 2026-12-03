// Purpose: stop(), destroy() and the whole connect, run, stop, disconnect, destroy lifecycle return
// in bounded time even when the quick stop is never confirmed, without hardware
// The seam is the link-time mock transport: mock_transport.cpp is linked in place of
// comms/canfd/transport.cpp, so the RT control thread runs against a fake Transport
//
// Contract: with no stop confirmation ever, stop() and manager.destroy() give up on their own window
// and return. Each blocking call is wrapped in a watchdog (a separate thread and _Exit)
//
// Scenarios:
//   A. The whole lifecycle with frames but no stop confirmation, stop() returning by an exception
//   B. destroy() while Running, close() giving up on its own stop window
//   C. Silence, connect() returning on its own first frame timeout
//   D. An unconfirmed stop() leaves the hand Faulted with E505, and stop() again is refused at once
//      with the same number
//   E. An app allocation while the loop runs succeeds beyond the memlock limit, the SDK locking
//      only its own memory
//   F. No quick stop is sent once a lost link has faulted the hand
//   G. The realtime setup shows only on the scheduler and memory rows of Connection Info, with no
//      separate warning when SCHED_FIFO or the memory lock is not applied
//
// Convention: anonymous namespace, check(bool, const char*) with g_failures, main prints PASS and
// returns g_failures

#include <sys/resource.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <new>
#include <string>
#include <thread>
#include <vector>

#include <aidin_hand2/hand/hand.hpp>
#include <aidin_hand2/hand/hand_manager.hpp>
#include <aidin_hand2/logging/logging.hpp>
#include <aidin_hand2/types/config.hpp>
#include <aidin_hand2/types/error.hpp>

#include "tests/liveness/mock_transport.hpp"

namespace
{

int g_failures = 0;
void check(bool ok, const char* what)
{
  if (!ok) {
    std::printf("FAIL: %s\n", what);
    ++g_failures;
  }
}

// Watchdog: run `call` on this thread, but a separate thread hard-kills the
// process (_Exit(1)) with a FAIL message if `call` has not returned within
// `budget`. A hang in stop()/destroy()/connect() therefore fails loudly and
// deterministically instead of stalling the test runner forever.
//
// Returns the wall-clock the call took (for reporting). Exceptions thrown by the
// public API (an error Status crossing the boundary) are caught and swallowed —
// for a liveness test only the RETURN matters, not the outcome. `threw` reports the
// outcome for the cases that assert on it.
template <class Callable>
double run_with_watchdog(const char* label, std::chrono::milliseconds budget, Callable&& call,
                         bool* threw = nullptr)
{
  std::atomic<bool> done{false};
  const auto start = std::chrono::steady_clock::now();

  std::thread watchdog([&done, label, budget] {
    const auto deadline = std::chrono::steady_clock::now() + budget;
    while (std::chrono::steady_clock::now() < deadline) {
      if (done.load(std::memory_order_acquire)) return;
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    if (!done.load(std::memory_order_acquire)) {
      std::printf("FAIL: %s did not return within %lld ms — HUNG (liveness violated)\n",
                  label, static_cast<long long>(budget.count()));
      std::fflush(stdout);
      std::_Exit(1);
    }
  });

  if (threw != nullptr) *threw = false;
  try {
    call();
  } catch (const aidin_hand2::Exception& e) {
    // Expected for stop() (quick stop never confirmed) and connect() (silence):
    // the call RETURNED control by throwing — that is the liveness we assert.
    if (threw != nullptr) *threw = true;
    std::printf("  (%s returned via Exception: %s)\n", label, e.what());
  } catch (...) {
    if (threw != nullptr) *threw = true;
    std::printf("  (%s returned via unknown exception)\n", label);
  }

  done.store(true, std::memory_order_release);
  watchdog.join();

  const auto elapsed = std::chrono::steady_clock::now() - start;
  return std::chrono::duration<double, std::milli>(elapsed).count();
}

using namespace aidin_hand2;

// stop()/close() drive-confirmation windows are 200 ms and the outer waits are
// 500 ms; a 5 s watchdog is comfortably above any bounded return yet far below a
// true hang.
constexpr std::chrono::milliseconds kWatchdog{5000};

HandConfig make_config()
{
  HandConfig config{"mock0", HandSide::Left, HandModel::Gen2};
  config.auto_home = false;   // no homing — run() enables directly (per task)
  return config;
}

// A. Full lifecycle. Every blocking call is watchdog-wrapped; the whole point is
//    stop() and destroy() unblock even though quick stop is never attained.
void test_full_lifecycle_bounded()
{
  mock::set_mode(mock::Mode::FramesNoQuickStop);
  HandManager manager;
  Hand hand = manager.create(make_config());

  run_with_watchdog("connect()", kWatchdog, [&] { hand.connect(); });
  run_with_watchdog("run()", kWatchdog, [&] { hand.run(); });

  // stop(): frames flow but bit5 never drops, so quick_stop_attained() stays
  // false forever. The stop-confirmation window MUST expire and unblock.
  const double stop_ms = run_with_watchdog("stop()", kWatchdog, [&] { hand.stop(); });
  check(stop_ms < static_cast<double>(kWatchdog.count()),
        "stop() returns within bounded time (window expires, no hang)");

  run_with_watchdog("disconnect()", kWatchdog, [&] { hand.disconnect(); });

  const double destroy_ms =
      run_with_watchdog("destroy()", kWatchdog, [&] { manager.destroy(hand); });
  check(destroy_ms < static_cast<double>(kWatchdog.count()),
        "destroy() returns within bounded time");
}

// B. destroy() while Running — exercises close()'s own stop-confirmation wait
//    (not the already-stopped fast path). This is the sharpest destroy() test:
//    close() latches Stopped, waits for a confirmation that never comes, and must
//    give up on its bounded timeout.
void test_destroy_while_running_bounded()
{
  mock::set_mode(mock::Mode::FramesNoQuickStop);
  HandManager manager;
  Hand hand = manager.create(make_config());

  run_with_watchdog("connect() [B]", kWatchdog, [&] { hand.connect(); });
  run_with_watchdog("run() [B]", kWatchdog, [&] { hand.run(); });

  const double destroy_ms =
      run_with_watchdog("destroy() while Running", kWatchdog, [&] { manager.destroy(hand); });
  check(destroy_ms < static_cast<double>(kWatchdog.count()),
        "destroy() while Running returns within bounded time (stop window unblocks close)");
}

// C. Silence — open() succeeds but no frame ever arrives; connect() must give up
//    on its own first-frame timeout (bounded), not block indefinitely. Then
//    destroy() of the never-connected hand is also bounded.
void test_silence_connect_bounded()
{
  mock::set_mode(mock::Mode::Silence);
  HandManager manager;
  Hand hand = manager.create(make_config());

  const double connect_ms =
      run_with_watchdog("connect() [silence]", kWatchdog, [&] { hand.connect(); });
  check(connect_ms < static_cast<double>(kWatchdog.count()),
        "connect() returns within bounded time under silence (first-frame timeout)");

  const double destroy_ms =
      run_with_watchdog("destroy() [silence]", kWatchdog, [&] { manager.destroy(hand); });
  check(destroy_ms < static_cast<double>(kWatchdog.count()),
        "destroy() after failed connect returns within bounded time");
}

// D. With the link alive and no quick stop confirmed within 1 s, stop() faults the hand with E505
//    and stop() again is refused at once with the same number
void test_unconfirmed_stop_faults()
{
  mock::set_mode(mock::Mode::FramesNoQuickStop);
  HandManager manager;
  Hand hand = manager.create(make_config());

  run_with_watchdog("connect() [D]", kWatchdog, [&] { hand.connect(); });
  run_with_watchdog("run() [D]", kWatchdog, [&] { hand.run(); });

  auto code_of = [&hand] {
    try {
      hand.stop();
    } catch (const Exception& error) {
      return error.code();
    }
    return std::uint16_t{0};
  };
  std::uint16_t first = 0;
  run_with_watchdog("stop() [D]", kWatchdog, [&] { first = code_of(); });
  check(first == error_code::kQuickStopTimeout, "an unconfirmed stop() fails with E505");
  check(hand.get_lifecycle() == HandLifecycle::Faulted, "an unconfirmed stop faults the hand");

  std::uint16_t second = 0;
  const double retry_ms = run_with_watchdog("stop() retry [D]", kWatchdog, [&] { second = code_of(); });
  check(second == error_code::kQuickStopTimeout, "stop() again in Faulted is refused with the cause");
  check(retry_ms < 100.0, "the refusal does not wait");

  run_with_watchdog("destroy() [D]", kWatchdog, [&] { manager.destroy(hand); });
}

// A sanitizer replaces mlock() with one that locks nothing, so VmLck stays 0 in that build
#if defined(__SANITIZE_THREAD__) || defined(__SANITIZE_ADDRESS__)
constexpr bool kMlockLocks = false;
#else
constexpr bool kMlockLocks = true;
#endif

// VmLck of /proc/self/status in kB, -1 = unreadable
long locked_kb()
{
  std::ifstream status("/proc/self/status");
  std::string line;
  while (std::getline(status, line)) {
    if (line.rfind("VmLck:", 0) == 0) return std::strtol(line.c_str() + 6, nullptr, 10);
  }
  return -1;
}

// E. An app allocation while the loop runs, which succeeds beyond the memlock limit because the SDK
//    locks only its own stack, core and code
void test_host_allocation_while_running()
{
  rlimit limit{};
  if (getrlimit(RLIMIT_MEMLOCK, &limit) != 0 || limit.rlim_cur == RLIM_INFINITY) {
    std::printf("  (memlock unlimited, E skipped)\n");
    return;
  }
  mock::set_mode(mock::Mode::FramesNoQuickStop);
  HandManager manager;
  Hand hand = manager.create(make_config());
  run_with_watchdog("connect() [E]", kWatchdog, [&] { hand.connect(); });

  // The lock is checked only when the limit is well above what the SDK locks
  if (limit.rlim_cur >= (32u << 20)) {
    if (kMlockLocks) {
      check(locked_kb() > 0, "the memory the loop uses is locked");
    } else {
      std::printf("  (sanitizer build, VmLck check skipped)\n");
    }
  }
  bool allocated = false;
  try {
    std::vector<char> block(limit.rlim_cur + (16u << 20), 1);
    allocated = block.back() == 1;
  } catch (const std::bad_alloc&) {
    allocated = false;
  }
  std::printf("  (VmLck %ld kB while the loop runs)\n", locked_kb());
  check(allocated, "an allocation beyond the memlock limit succeeds while the loop runs");

  run_with_watchdog("destroy() [E]", kWatchdog, [&] { manager.destroy(hand); });
}

// F. A bus with the link lost has no node to acknowledge a frame, so nothing is sent once that
//    fault is in, the quick stop included
void test_no_quick_stop_after_link_loss()
{
  mock::set_mode(mock::Mode::FramesNoQuickStop);
  HandManager manager;
  Hand hand = manager.create(make_config());
  run_with_watchdog("connect() [F]", kWatchdog, [&] { hand.connect(); });
  run_with_watchdog("run() [F]", kWatchdog, [&] { hand.run(); });

  mock::set_mode(mock::Mode::Silence);
  bool faulted = false;
  for (int poll = 0; poll < 100 && !faulted; ++poll) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    faulted = hand.get_diagnostics().lifecycle == HandLifecycle::Faulted;
  }
  check(faulted, "precondition, a lost link faults the hand");

  // Long enough for the TX of the cycle that judged the fault to finish
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  check(!mock::quick_stop_sent(), "no quick stop is sent once the link is lost");

  run_with_watchdog("destroy() [F]", kWatchdog, [&] { manager.destroy(hand); });
}

// G. The realtime setup is the environment, not a failure, and shows in Connection Info only
void test_realtime_setup_in_connection_info_only()
{
  std::vector<std::string> warnings;
  std::string connection_info;
  set_log_callback([&](LogLevel level, const std::string& message) {
    if (level == LogLevel::Warn) warnings.push_back(message);
    if (message.find("Connection Info") != std::string::npos) connection_info = message;
  });

  mock::set_mode(mock::Mode::FramesNoQuickStop);
  HandManager manager;
  Hand hand = manager.create(make_config());
  run_with_watchdog("connect() [G]", kWatchdog, [&] { hand.connect(); });
  run_with_watchdog("destroy() [G]", kWatchdog, [&] { manager.destroy(hand); });
  set_log_callback(nullptr);

  check(connection_info.find("\nscheduler   ") != std::string::npos, "Connection Info has a scheduler row");
  for (const std::string& warning : warnings) {
    check(warning.find("SCHED_FIFO") == std::string::npos, "the SCHED_FIFO result is not a warning");
    check(warning.find("memory not locked") == std::string::npos, "the memory lock result is not a warning");
  }
}

}  // namespace

int main()
{
  test_full_lifecycle_bounded();
  test_destroy_while_running_bounded();
  test_silence_connect_bounded();
  test_unconfirmed_stop_faults();
  test_host_allocation_while_running();
  test_no_quick_stop_after_link_loss();
  test_realtime_setup_in_connection_info_only();
  if (g_failures == 0) {
    std::printf("liveness_test: PASS\n");
  }
  return g_failures;
}
