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
//   C. Silence, connect() returning on its own first frame timeout, with a Debug record of the
//      message alone
//   D. An unconfirmed stop() leaves the hand Faulted with E505, and stop() again is refused at once
//      with the same number. The fault record holds the diagnostics, and the failed stop() has no
//      record of its own
//   E. An app allocation while the loop runs succeeds beyond the memlock limit, the SDK locking
//      only its own memory
//   F. No quick stop is sent once a lost link has faulted the hand
//   G. The realtime setup shows only on the scheduler and memory rows of Connection Info, with no
//      separate warning when SCHED_FIFO or the memory lock is not applied
//   H. With the default tactile policy connect() waits for every tactile frame, and E401 names the
//      ones that never came
//   I. A LooseSafe tactile policy connects without them, and link_health, alert and a warning show
//      what is missing
//   J. An actuator whose slot stays 0 after the settle time is NoResponse
//   K. A tactile frame lost while running faults a StrictSafe tactile policy with E403 and only
//      warns under Safe
//   L. TactileOnly connects on any tactile frame and never faults on the missing ones
//   M. run() refuses to start, staying Connected, on a lost tactile frame (E403), a silent
//      actuator (E501) or an actuator error the hand policy does not clear (E502), and
//      clear_fault() leaves only the errors the policy clears on the way. The E501 has a Debug
//      record showing the actuator
//   N. In a run, the third counted actuator error or enable loss faults the hand with E507 and
//      marks the actuators in error, UnderVoltage is not counted under Safe and nothing under
//      LooseSafe, and errors in the same cycle all count. Uncounted errors repeating within a
//      second are written once and counted after that. An error still there after 100 ms, or
//      after 1 s for an UnderVoltage under Safe, faults the hand with E506 whatever the count
//   O. A homing whose drives never enable fails home() with E504 naming the phase, marks each
//      actuator HomingEnableTimeout and returns to Connected
//   P. A program that ends or stops abruptly with the hand running sends the quick stop first,
//      on std::terminate, exit(), an unhandled SIGTERM and Ctrl+Z, and then ends or stops as it
//      would have, while a SIGINT the app handles is left to the app. Each runs in a forked
//      child, which mirrors mock::quick_stop_sent() into memory shared with this process
//
// Convention: anonymous namespace, check(bool, const char*) with g_failures, main prints PASS and
// returns g_failures

#include <signal.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <csignal>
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

// The link health of one frame, found by its name in the hand's frame_names
float link_health(const aidin_hand2::Hand& hand, const aidin_hand2::Diagnostics& diagnostics,
                  const std::string& frame)
{
  const std::vector<std::string>& names = hand.get_description().frame_names;
  for (std::size_t i = 0; i < names.size() && i < diagnostics.link_health.size(); ++i) {
    if (names[i] == frame) return diagnostics.link_health[i];
  }
  return -2.0F;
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

// Above the 10 s connect() gives the hand to appear
constexpr std::chrono::milliseconds kConnectWatchdog{15000};

// The 1 s settle time after the first frames, with a margin
constexpr std::chrono::milliseconds kAfterSettle{1300};

// Frame masks, bit i is canfd::StateFrame i
constexpr unsigned kHandFrames  = 0x00F;
constexpr unsigned kThumbFrame  = 0x010;

HandConfig make_config()
{
  HandConfig config{"mock0", HandSide::Left, HandModel::Gen2};
  config.auto_home = false;   // no homing — run() enables directly (per task)
  return config;
}

// Collects the records from one level up while it is alive
struct LogLines {
  LogLevel level;
  std::vector<std::string> lines;
  explicit LogLines(LogLevel lowest) : level(lowest)
  {
    set_log_callback([this](const LogRecord& record) {
      if (record.level >= level) lines.push_back(record.message);
    });
  }
  ~LogLines() { set_log_callback(nullptr); }

  // The first record containing text, empty when none does
  std::string find(const std::string& text) const
  {
    for (const std::string& line : lines) {
      if (line.find(text) != std::string::npos) return line;
    }
    return "";
  }
  bool has(const std::string& text) const { return !find(text).empty(); }
};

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
  LogLines debug(LogLevel::Debug);
  mock::set_mode(mock::Mode::Silence);
  HandManager manager;
  Hand hand = manager.create(make_config());

  const double connect_ms =
      run_with_watchdog("connect() [silence]", kConnectWatchdog, [&] { hand.connect(); });
  check(connect_ms < static_cast<double>(kConnectWatchdog.count()),
        "connect() returns within bounded time under silence (first-frame timeout)");

  const double destroy_ms =
      run_with_watchdog("destroy() [silence]", kWatchdog, [&] { manager.destroy(hand); });
  check(destroy_ms < static_cast<double>(kWatchdog.count()),
        "destroy() after failed connect returns within bounded time");

  const std::string record = debug.find("cannot connect hand: no data received");
  check(!record.empty(), "C: the failure is written at Debug");
  check(record.find('\n') == std::string::npos, "C: with no frame there is only its message");
}

// D. With the link alive and no quick stop confirmed within 1 s, stop() faults the hand with E505
//    and stop() again is refused at once with the same number
void test_unconfirmed_stop_faults()
{
  LogLines debug(LogLevel::Debug);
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
  const std::string record = debug.find("hand faulted (quick stop timed out)");
  check(record.find(" Diagnostics ---") != std::string::npos && record.find("\nalert       Error\n") != std::string::npos,
        "D: the fault record carries the Diagnostics block");
  check(record.find("\n15          ") != std::string::npos, "D: with each actuator");
  check(record.find("\nloop        ") != std::string::npos, "D: and the loop");
  check(record.find("\ncounted") == std::string::npos, "D: with no counted row when nothing was counted");
  check(!debug.has("cannot stop hand"), "D: a failure that faulted the hand has no record of its own");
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
  set_log_callback([&](const LogRecord& record) {
    if (record.level == LogLevel::Warn) warnings.push_back(record.message);
    if (record.message.find("Connection Info") != std::string::npos) connection_info = record.message;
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

// H. Hand frames and the thumb only, with the default Safe tactile policy
void test_missing_tactile_frames_refuse_connect()
{
  mock::set_mode(mock::Mode::FramesNoQuickStop);
  mock::set_frames(kHandFrames | kThumbFrame);
  HandManager manager;
  Hand hand = manager.create(make_config());

  int code = 0;
  std::string message;
  run_with_watchdog("connect() [H]", kConnectWatchdog, [&] {
    try {
      hand.connect();
    } catch (const Exception& error) {
      code = error.code();
      message = error.what();
    }
  });
  check(code == error_code::kNoFirstFrame, "H: missing tactile frames fail connect() with E401");
  check(message.find("index") != std::string::npos && message.find("palm2") != std::string::npos,
        "H: the message names the missing tactile frames");
  check(message.find("thumb") == std::string::npos, "H: the message leaves out the frame that came");
  run_with_watchdog("destroy() [H]", kWatchdog, [&] { manager.destroy(hand); });
}

// I. Hand frames only, with a LooseSafe tactile policy
void test_loose_tactile_connects_without_tactile()
{
  LogLines warnings(LogLevel::Warn);
  mock::set_mode(mock::Mode::FramesNoQuickStop);
  mock::set_frames(kHandFrames);
  HandConfig config = make_config();
  config.tactile_safety_policy = SafetyPolicy::LooseSafe;
  HandManager manager;
  Hand hand = manager.create(config);

  bool threw = false;
  run_with_watchdog("connect() [I]", kWatchdog, [&] { hand.connect(); }, &threw);
  check(!threw, "I: connect() succeeds without tactile frames under LooseSafe");
  std::this_thread::sleep_for(kAfterSettle);
  const Diagnostics diagnostics = hand.get_diagnostics();
  const float position = link_health(hand, diagnostics, "position");
  check(position > 1.5F && position < 3.0F, "I: a hand frame shows its mean interval, about one 2 ms cycle");
  check(link_health(hand, diagnostics, "thumb") == 0.0F, "I: a tactile frame that never came shows 0");
  check(diagnostics.alert == Alert::Warn, "I: missing tactile frames are a warning");
  run_with_watchdog("destroy() [I]", kWatchdog, [&] { manager.destroy(hand); });
  check(warnings.has("frames not arriving: thumb"), "I: the settle report names the missing frames");
}

// J. Actuator 3 never reports
void test_silent_actuator_is_no_response()
{
  LogLines warnings(LogLevel::Warn);
  mock::set_mode(mock::Mode::FramesNoQuickStop);
  mock::set_silent_actuators(1u << 3);
  HandManager manager;
  Hand hand = manager.create(make_config());

  run_with_watchdog("connect() [J]", kWatchdog, [&] { hand.connect(); });
  const ActuatorIssue before = hand.get_diagnostics().actuator_health[3].issue;
  std::this_thread::sleep_for(kAfterSettle);
  const Diagnostics diagnostics = hand.get_diagnostics();
  check(before == ActuatorIssue::None, "J: no NoResponse before the settle time");
  check(diagnostics.actuator_health[3].issue == ActuatorIssue::NoResponse, "J: the silent actuator is NoResponse");
  check(diagnostics.actuator_health[2].issue == ActuatorIssue::None, "J: the others have no issue");
  check(diagnostics.alert == Alert::Error, "J: an actuator issue is an error");
  run_with_watchdog("destroy() [J]", kWatchdog, [&] { manager.destroy(hand); });
  check(warnings.has("actuators not responding or still booting: 3"), "J: the settle report names it");
}

// K. All frames, then the tactile ones stop while running
void tactile_lost_while_running(SafetyPolicy policy, bool expect_fault)
{
  mock::set_mode(mock::Mode::Drives);
  HandConfig config = make_config();
  config.tactile_safety_policy = policy;
  HandManager manager;
  Hand hand = manager.create(config);

  run_with_watchdog("connect() [K]", kWatchdog, [&] { hand.connect(); });
  run_with_watchdog("run() [K]", kWatchdog, [&] { hand.run(); });
  check(hand.get_lifecycle() == HandLifecycle::Running, "K: premise, the hand is running");
  mock::set_frames(kHandFrames);
  std::this_thread::sleep_for(std::chrono::milliseconds(300));

  const Diagnostics diagnostics = hand.get_diagnostics();
  if (expect_fault) {
    check(diagnostics.lifecycle == HandLifecycle::Faulted, "K: StrictSafe faults on a lost tactile frame");
    check(diagnostics.error_code == error_code::kReceiveLost, "K: with E403");
  } else {
    check(diagnostics.lifecycle == HandLifecycle::Running, "K: Safe keeps running");
    check(link_health(hand, diagnostics, "thumb") == -1.0F, "K: the lost tactile frame shows -1");
    check(diagnostics.alert == Alert::Warn, "K: and is a warning");
    run_with_watchdog("stop() [K]", kWatchdog, [&] { hand.stop(); });
  }
  run_with_watchdog("destroy() [K]", kWatchdog, [&] { manager.destroy(hand); });
}

void test_tactile_lost_while_running()
{
  tactile_lost_while_running(SafetyPolicy::StrictSafe, true);
  tactile_lost_while_running(SafetyPolicy::Safe, false);
}

// L. TactileOnly with the thumb frame only
void test_tactile_only_reads_what_comes()
{
  LogLines warnings(LogLevel::Warn);
  mock::set_mode(mock::Mode::FramesNoQuickStop);
  mock::set_frames(kThumbFrame);
  HandConfig config = make_config();
  config.connection_mode = ConnectionMode::TactileOnly;
  HandManager manager;
  Hand hand = manager.create(config);

  bool threw = false;
  run_with_watchdog("connect() [L]", kWatchdog, [&] { hand.connect(); }, &threw);
  check(!threw, "L: TactileOnly connects on one tactile frame");
  mock::set_frames(0);
  std::this_thread::sleep_for(kAfterSettle);
  check(hand.get_lifecycle() == HandLifecycle::Connected, "L: a lost tactile frame never faults TactileOnly");
  run_with_watchdog("destroy() [L]", kWatchdog, [&] { manager.destroy(hand); });
  check(warnings.has("frames not arriving: index"), "L: the settle report names the missing frames");
}

// Connects a Drives hand, applies setup, waits out the settle time and makes call, returning its
// error number, 0 when it went through, and the lifecycle after it
template <class Setup, class Call>
int code_after(const HandConfig& config, Setup&& setup, Call&& call, HandLifecycle& after)
{
  mock::set_mode(mock::Mode::Drives);
  HandManager manager;
  Hand hand = manager.create(config);
  run_with_watchdog("connect() [M]", kWatchdog, [&] { hand.connect(); });
  setup();
  std::this_thread::sleep_for(kAfterSettle);
  int code = 0;
  run_with_watchdog("call [M]", kWatchdog, [&] {
    try {
      call(hand);
    } catch (const Exception& error) {
      code = error.code();
    }
  });
  after = hand.get_lifecycle();
  if (after == HandLifecycle::Running) run_with_watchdog("stop() [M]", kWatchdog, [&] { hand.stop(); });
  run_with_watchdog("destroy() [M]", kWatchdog, [&] { manager.destroy(hand); });
  return code;
}

void test_start_checks()
{
  constexpr unsigned kUnderVoltage = 0x3220;
  constexpr unsigned kOverCurrent  = 0x2310;
  const auto run = [](Hand& hand) { hand.run(); };
  const auto clear = [](Hand& hand) { hand.clear_fault(); };
  const auto under_voltage = [] { mock::set_error_code(1u << 2, kUnderVoltage); };
  const auto over_current = [] { mock::set_error_code(1u << 2, kOverCurrent); };
  HandLifecycle after{};
  HandConfig safe = make_config();
  HandConfig strict = make_config();
  strict.hand_safety_policy = SafetyPolicy::StrictSafe;
  HandConfig loose = make_config();
  loose.hand_safety_policy = SafetyPolicy::LooseSafe;

  check(code_after(safe, under_voltage, run, after) == 0, "M: Safe runs over an UnderVoltage");
  check(code_after(safe, over_current, run, after) == error_code::kErrorReported, "M: Safe refuses another error, E502");
  check(after == HandLifecycle::Connected, "M: the refused run() stays Connected");
  check(code_after(strict, under_voltage, run, after) == error_code::kErrorReported, "M: StrictSafe refuses an UnderVoltage");
  check(code_after(loose, over_current, run, after) == 0, "M: LooseSafe runs over any error");

  {
    LogLines debug(LogLevel::Debug);
    check(code_after(safe, [] { mock::set_silent_actuators(1u << 4); }, run, after) == error_code::kNoResponse,
          "M: a silent actuator refuses run(), E501");
    const std::string record = debug.find("cannot run hand: actuators not responding (4)");
    check(record.find("\n4           no        NoResponse              None\n") != std::string::npos,
          "M: the failure is written at Debug with the actuator behind it");
  }
  check(code_after(safe, [] { mock::set_frames(kHandFrames); }, run, after) == error_code::kReceiveLost,
        "M: a lost tactile frame refuses run() under Safe, E403");
  check(after == HandLifecycle::Connected, "M: and stays Connected");

  // The mock keeps reporting the error, as a drive whose reset did not take
  check(code_after(safe, under_voltage, clear, after) == 0, "M: clear_fault() leaves an UnderVoltage under Safe");
  check(code_after(safe, over_current, clear, after) == error_code::kErrorClearFailed,
        "M: clear_fault() fails on another error, E506");
  check(after == HandLifecycle::Connected, "M: the failed clear_fault() from Connected stays Connected");
  check(code_after(strict, under_voltage, clear, after) == error_code::kErrorClearFailed,
        "M: StrictSafe clear_fault() fails on an UnderVoltage");
}

// Runs a Drives hand under policy, makes errors happen in the run and reads the diagnostics after
template <class Errors>
Diagnostics after_errors(SafetyPolicy policy, Errors&& errors, std::string* refusal = nullptr)
{
  mock::set_mode(mock::Mode::Drives);
  HandConfig config = make_config();
  config.hand_safety_policy = policy;
  HandManager manager;
  Hand hand = manager.create(config);
  run_with_watchdog("connect() [N]", kWatchdog, [&] { hand.connect(); });
  run_with_watchdog("run() [N]", kWatchdog, [&] { hand.run(); });
  errors();
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  const Diagnostics diagnostics = hand.get_diagnostics();
  if (refusal != nullptr) {
    try {
      hand.set_command(Idle{});
    } catch (const Exception& error) {
      *refusal = error.what();
    }
  }
  if (diagnostics.lifecycle == HandLifecycle::Running) {
    run_with_watchdog("stop() [N]", kWatchdog, [&] { hand.stop(); });
  }
  run_with_watchdog("destroy() [N]", kWatchdog, [&] { manager.destroy(hand); });
  return diagnostics;
}

// The same actuator reports the code times times, clearing it in between
void repeat_error(unsigned actuators, unsigned code, int times)
{
  for (int i = 0; i < times; ++i) {
    mock::set_error_code(actuators, code);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    mock::set_error_code(0, 0);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
  }
}

void test_error_limit()
{
  constexpr unsigned kUnderVoltage = 0x3220;
  constexpr unsigned kOverCurrent  = 0x2310;
  LogLines warnings(LogLevel::Warn);

  std::string refusal;
  Diagnostics diagnostics =
      after_errors(SafetyPolicy::Safe, [] { repeat_error(1u << 2, kOverCurrent, 3); }, &refusal);
  check(diagnostics.lifecycle == HandLifecycle::Faulted, "N: the third error of a run faults the hand");
  check(diagnostics.error_code == error_code::kErrorLimitReached, "N: with E507");
  check(diagnostics.actuator_health[2].issue == ActuatorIssue::ErrorLimitReached, "N: the actuator in error is marked");
  check(refusal.find("actuator error limit reached: 2 ") != std::string::npos, "N: a refused call names it");
  check(warnings.has("actuator 2 OverCurrentError (0x2310), 2 of 3"), "N: the errors before the limit are counted");
  check(warnings.has("\ncounted     2 OverCurrentError (0x2310), 2 OverCurrentError (0x2310),\n"
                     "            2 OverCurrentError (0x2310)\n"),
        "N: the fault record lists them with the one that reached the limit");

  diagnostics = after_errors(SafetyPolicy::Safe, [] { repeat_error(1u << 2, kUnderVoltage, 3); });
  check(diagnostics.lifecycle == HandLifecycle::Running, "N: Safe does not count UnderVoltage");
  diagnostics = after_errors(SafetyPolicy::StrictSafe, [] { repeat_error(1u << 2, kUnderVoltage, 3); });
  check(diagnostics.lifecycle == HandLifecycle::Faulted, "N: StrictSafe counts UnderVoltage");
  diagnostics = after_errors(SafetyPolicy::LooseSafe, [] { repeat_error(1u << 2, kOverCurrent, 3); });
  check(diagnostics.lifecycle == HandLifecycle::Running, "N: LooseSafe counts nothing");
  check(warnings.has("actuator 2 repeated within 1 s: errors 2, clears 2, last OverCurrentError (0x2310)"),
        "N: errors repeating within a second are counted after the first one");

  diagnostics = after_errors(SafetyPolicy::Safe, [] { mock::set_error_code(0x7u, kOverCurrent); });
  check(diagnostics.lifecycle == HandLifecycle::Faulted, "N: three actuators in one cycle reach the limit at once");
  check(diagnostics.actuator_health[0].issue == ActuatorIssue::ErrorLimitReached &&
            diagnostics.actuator_health[2].issue == ActuatorIssue::ErrorLimitReached,
        "N: all of them are marked");

  diagnostics = after_errors(SafetyPolicy::Safe, [] { mock::set_drives_enable(false); });
  check(diagnostics.error_code == error_code::kErrorLimitReached, "N: enable losses without an error code count too");
  check(diagnostics.actuator_health[5].issue == ActuatorIssue::ErrorLimitReached, "N: and are marked");
  check(warnings.has("\ncounted     0 EnableLost, 1 EnableLost, 2 EnableLost, 3 EnableLost,\n"),
        "N: the fault record lists all sixteen, wrapped");

  // The mock keeps the code up, as a drive whose reset does not take
  const auto stays = [](unsigned code, int ms) {
    return [code, ms] {
      mock::set_error_code(1u << 2, code);
      std::this_thread::sleep_for(std::chrono::milliseconds(ms));
    };
  };
  refusal.clear();
  diagnostics = after_errors(SafetyPolicy::Safe, stays(kOverCurrent, 200), &refusal);
  check(diagnostics.error_code == error_code::kErrorClearFailed, "N: an error not cleared in 100 ms faults the hand, E506");
  check(diagnostics.actuator_health[2].issue == ActuatorIssue::ErrorClearFailed, "N: and marks the actuator");
  check(refusal.find("actuator errors not cleared: 2 OverCurrentError") != std::string::npos, "N: a refused call names it");
  diagnostics = after_errors(SafetyPolicy::Safe, stays(kUnderVoltage, 500));
  check(diagnostics.lifecycle == HandLifecycle::Running, "N: Safe gives an UnderVoltage 1 s");
  diagnostics = after_errors(SafetyPolicy::Safe, stays(kUnderVoltage, 1200));
  check(diagnostics.error_code == error_code::kErrorClearFailed, "N: and faults on one that lasts longer");
  diagnostics = after_errors(SafetyPolicy::LooseSafe, stays(kOverCurrent, 200));
  check(diagnostics.lifecycle == HandLifecycle::Running, "N: LooseSafe has no recovery time");
}

// O. The drives never leave Switch On Disabled, so homing runs out its 4 s enable window
void test_homing_failure_marks_actuators()
{
  mock::set_mode(mock::Mode::Drives);
  mock::set_drives_enable(false);
  HandManager manager;
  Hand hand = manager.create(make_config());
  run_with_watchdog("connect() [O]", kWatchdog, [&] { hand.connect(); });

  int code = 0;
  std::string message;
  run_with_watchdog("home() [O]", std::chrono::milliseconds(10000), [&] {
    try {
      hand.home();
    } catch (const Exception& error) {
      code = error.code();
      message = error.what();
    }
  });
  const Diagnostics diagnostics = hand.get_diagnostics();
  check(code == error_code::kHomingFailed, "O: home() fails with E504");
  check(message.find("homing failed at (1/6) Enable") != std::string::npos, "O: the message names the phase");
  check(diagnostics.actuator_health[0].issue == ActuatorIssue::HomingEnableTimeout,
        "O: each actuator that did not enable is marked");
  check(diagnostics.lifecycle == HandLifecycle::Connected, "O: the failed home() returns to Connected");
  check(diagnostics.homing_state == HomingState::Failed, "O: homing_state is Failed");
  run_with_watchdog("destroy() [O]", kWatchdog, [&] { manager.destroy(hand); });
}

// P. Set in shared memory by a forked child once its quick stop went out
std::atomic<int>* g_child_saw_quick_stop = nullptr;

// Forks a child that runs a hand and then calls end, returning its pid
// prepare runs in the child before the hand exists, as an app's own setup would
template <class Prepare, class End>
pid_t start_child(Prepare&& prepare, End&& end)
{
  g_child_saw_quick_stop->store(0);
  const pid_t pid = fork();
  if (pid != 0) return pid;

  // No core file from the signals that leave one
  const rlimit no_core{0, 0};
  setrlimit(RLIMIT_CORE, &no_core);
  prepare();
  mock::set_mode(mock::Mode::FramesNoQuickStop);

  // Never destroyed, the end is abrupt
  auto* manager = new HandManager;
  Hand hand = manager->create(make_config());
  try {
    hand.connect();
    hand.run();
  } catch (...) {
    _exit(90);
  }
  std::thread([] {
    while (true) {
      if (mock::quick_stop_sent()) g_child_saw_quick_stop->store(1);
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }).detach();
  end();
  std::this_thread::sleep_for(std::chrono::seconds(2));
  _exit(91);
}

int wait_child(pid_t pid, int options = 0)
{
  int status = 0;
  waitpid(pid, &status, options);
  return status;
}

void test_abrupt_end_stops_first()
{
  int status = wait_child(start_child([] {}, [] { std::terminate(); }));
  check(WIFSIGNALED(status) && WTERMSIG(status) == SIGABRT, "P: std::terminate still aborts");
  check(g_child_saw_quick_stop->load() == 1, "P: after the quick stop");

  status = wait_child(start_child([] {}, [] { std::exit(7); }));
  check(WIFEXITED(status) && WEXITSTATUS(status) == 7, "P: exit() keeps its status");
  check(g_child_saw_quick_stop->load() == 1, "P: after the quick stop");

  status = wait_child(start_child([] {}, [] { kill(getpid(), SIGTERM); }));
  check(WIFSIGNALED(status) && WTERMSIG(status) == SIGTERM, "P: an unhandled SIGTERM still ends the program");
  check(g_child_saw_quick_stop->load() == 1, "P: after the quick stop");

  const pid_t stopped = start_child([] {}, [] { kill(getpid(), SIGTSTP); });
  status = wait_child(stopped, WUNTRACED);
  check(WIFSTOPPED(status) && WSTOPSIG(status) == SIGTSTP, "P: Ctrl+Z still stops the program");
  check(g_child_saw_quick_stop->load() == 1, "P: after the quick stop");
  kill(stopped, SIGKILL);
  (void)wait_child(stopped);

  // The app's own SIGINT handler keeps the hand running, and the child reports what it saw
  status = wait_child(start_child([] { std::signal(SIGINT, [](int) {}); },
                                  [] {
                                    kill(getpid(), SIGINT);
                                    std::this_thread::sleep_for(std::chrono::milliseconds(200));
                                    _exit(mock::quick_stop_sent() ? 3 : 0);
                                  }));
  check(WIFEXITED(status) && WEXITSTATUS(status) == 0, "P: a SIGINT the app handles is left to the app");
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
  test_missing_tactile_frames_refuse_connect();
  test_loose_tactile_connects_without_tactile();
  test_silent_actuator_is_no_response();
  test_tactile_lost_while_running();
  test_tactile_only_reads_what_comes();
  test_start_checks();
  test_error_limit();
  test_homing_failure_marks_actuators();

  // Last, with no hand left in this process to fork along
  void* shared = mmap(nullptr, sizeof(std::atomic<int>), PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0);
  g_child_saw_quick_stop = new (shared) std::atomic<int>(0);
  test_abrupt_end_stops_first();

  if (g_failures == 0) {
    std::printf("liveness_test: PASS\n");
  }
  return g_failures;
}
