// Hand lifecycle on the mock transport, without hardware
// Bounded returns, tactile and actuator faults, start checks, another master, TX stalls and abrupt ends

#include <signal.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <iterator>
#include <limits>
#include <new>
#include <string>
#include <thread>
#include <vector>

#include <aidin_hand2/hand/hand.hpp>
#include <aidin_hand2/hand/hand_manager.hpp>
#include <aidin_hand2/logging/logging.hpp>
#include <aidin_hand2/types/config.hpp>
#include <aidin_hand2/types/error.hpp>

#include "hand_core/hand_core.hpp"
#include "tests/liveness/mock_transport.hpp"

namespace aidin_hand2::test
{
// The mock drives never complete a homing
struct HandCoreTestPeer {
  static void mark_homed(HandCore& core) { core.homing_state_.store(HomingState::Succeeded); }
};
}  // namespace aidin_hand2::test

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

aidin_hand2::Diagnostics read_diagnostics(const aidin_hand2::Hand& hand)
{
  aidin_hand2::Diagnostics diagnostics(hand.get_description());
  hand.get_diagnostics(diagnostics);
  return diagnostics;
}

// One frame's or the command's entry in CommsHealth
struct Link {
  aidin_hand2::CommsStatus status{aidin_hand2::CommsStatus::Inactive};
  float interval_ms{std::numeric_limits<float>::quiet_NaN()};
};

// The named frame, Inactive with no interval when there is no such frame
Link receive_link(const aidin_hand2::Hand& hand, const aidin_hand2::Diagnostics& diagnostics,
                  const std::string& frame)
{
  const std::vector<std::string>& names = hand.get_description().receive_names;
  const aidin_hand2::CommsHealth& comms = diagnostics.comms_health;
  for (std::size_t i = 0; i < names.size() && i < comms.receive_status.size(); ++i) {
    if (names[i] == frame) return {comms.receive_status[i], comms.receive_interval_ms[i]};
  }
  return {};
}

// The command, Inactive with no interval when there is no such entry
Link transmit_link(const aidin_hand2::Hand& hand, const aidin_hand2::Diagnostics& diagnostics)
{
  const std::vector<std::string>& names = hand.get_description().transmit_names;
  const aidin_hand2::CommsHealth& comms = diagnostics.comms_health;
  for (std::size_t i = 0; i < names.size() && i < comms.transmit_status.size(); ++i) {
    if (names[i] == "command") return {comms.transmit_status[i], comms.transmit_interval_ms[i]};
  }
  return {};
}

// Elapsed ms of call, the process ending with a FAIL when call outlives budget
// An exception counts as a return and sets threw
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

// Above the 1 s stop confirmation window, far below a true hang
constexpr std::chrono::milliseconds kWatchdog{5000};

// Above the 10 s connect() gives the hand to appear
constexpr std::chrono::milliseconds kConnectWatchdog{15000};

// The 1 s settle time after the first frames, with a margin
constexpr std::chrono::milliseconds kAfterSettle{1300};

// Frame masks, bit i is canfd::StateFrame i
constexpr unsigned kHandFrames  = 0x00F;
constexpr unsigned kStatusFrame = 0x008;
constexpr unsigned kAllFrames   = 0xFFF;
constexpr unsigned kThumbFrame  = 0x010;

HandConfig make_config()
{
  HandConfig config{"mock0", HandSide::Left, HandModel::Gen2};
  config.auto_home = false;   // run() enables without homing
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

// A. The whole lifecycle is bounded with frames but no stop confirmation
void test_full_lifecycle_bounded()
{
  mock::set_mode(mock::Mode::FramesNoQuickStop);
  HandManager manager;
  Hand hand = manager.create(make_config());

  run_with_watchdog("connect()", kWatchdog, [&] { hand.connect(); });
  run_with_watchdog("run()", kWatchdog, [&] { hand.run(); });

  const double stop_ms = run_with_watchdog("stop()", kWatchdog, [&] { hand.stop(); });
  check(stop_ms < static_cast<double>(kWatchdog.count()),
        "stop() returns within bounded time (window expires, no hang)");

  run_with_watchdog("disconnect()", kWatchdog, [&] { hand.disconnect(); });

  const double destroy_ms =
      run_with_watchdog("destroy()", kWatchdog, [&] { manager.destroy(hand); });
  check(destroy_ms < static_cast<double>(kWatchdog.count()),
        "destroy() returns within bounded time");
}

// B. destroy() while Running, close() giving up on its own stop window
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

// C. Silence, connect() timing out with a one-line Debug record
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

// D. An unconfirmed stop() faults with E505, and stop() again is refused at once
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
  check(first == error_code::kStopTimeout, "an unconfirmed stop() fails with E505");
  check(hand.get_lifecycle() == HandLifecycle::Faulted, "an unconfirmed stop faults the hand");

  std::uint16_t second = 0;
  const double retry_ms = run_with_watchdog("stop() retry [D]", kWatchdog, [&] { second = code_of(); });
  check(second == error_code::kStopTimeout, "stop() again in Faulted is refused with the cause");
  check(retry_ms < 100.0, "the refusal does not wait");

  run_with_watchdog("destroy() [D]", kWatchdog, [&] { manager.destroy(hand); });
  const std::string record = debug.find("hand faulted (stop timed out)");
  check(record.find(" Diagnostics ---") != std::string::npos && record.find("\nalert       Error\n") != std::string::npos,
        "D: the fault record carries the Diagnostics block");
  check(record.find("\n15          ") != std::string::npos, "D: with each actuator");
  check(record.find("\nloop        ") != std::string::npos, "D: and the loop");
  check(record.find("\ncounted") == std::string::npos, "D: with no counted row when nothing was counted");
  check(!debug.has("cannot stop hand"), "D: a failure that faulted the hand has no record of its own");
}

// Under a sanitizer mlock() locks nothing and VmLck stays 0
#if defined(__SANITIZE_THREAD__) || defined(__SANITIZE_ADDRESS__)
constexpr bool kMlockLocks = false;
#else
constexpr bool kMlockLocks = true;
#endif

// VmLck of /proc/self/status, -1 = unreadable
long locked_kb()
{
  std::ifstream status("/proc/self/status");
  std::string line;
  while (std::getline(status, line)) {
    if (line.rfind("VmLck:", 0) == 0) return std::strtol(line.c_str() + 6, nullptr, 10);
  }
  return -1;
}

// E. An app allocation past the memlock limit succeeds with the SDK's memory locked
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

// F. No quick stop is sent once a lost link has faulted the hand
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
    faulted = hand.get_lifecycle() == HandLifecycle::Faulted;
  }
  check(faulted, "precondition, a lost link faults the hand");

  // Long enough for the TX of the cycle that judged the fault to finish
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  check(!mock::quick_stop_sent(), "no quick stop is sent once the link is lost");

  run_with_watchdog("destroy() [F]", kWatchdog, [&] { manager.destroy(hand); });
}

// G. The realtime setup shows in Connection Info and never as a warning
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

// H. Hand frames and the thumb only, with the Safe tactile policy
void test_missing_tactile_frames_refuse_connect()
{
  mock::set_mode(mock::Mode::FramesNoQuickStop);
  mock::set_frames(kHandFrames | kThumbFrame);
  HandConfig config = make_config();
  config.tactile_safety_policy = SafetyPolicy::Safe;
  HandManager manager;
  Hand hand = manager.create(config);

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
  check(message.find("index (0x232)") != std::string::npos && message.find("palm2 (0x238)") != std::string::npos,
        "H: the message names the missing tactile frames with their ids");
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
  const Diagnostics diagnostics = read_diagnostics(hand);
  const Link position = receive_link(hand, diagnostics, "position");
  check(position.status == CommsStatus::Ok, "I: a hand frame that arrives is Ok");
  check(position.interval_ms > 0.5F && position.interval_ms < 10.0F,
        "I: and shows the time between its last two arrivals, about one 2 ms cycle");
  check(receive_link(hand, diagnostics, "status").status == CommsStatus::Ok, "I: the status frame is named status");
  const Link thumb = receive_link(hand, diagnostics, "thumb");
  check(thumb.status == CommsStatus::Inactive && std::isnan(thumb.interval_ms),
        "I: a tactile frame that never came is Inactive with no interval");
  check(diagnostics.alert == Alert::Warn, "I: missing tactile frames are a warning");
  run_with_watchdog("destroy() [I]", kWatchdog, [&] { manager.destroy(hand); });
  check(warnings.has("frames not arriving: thumb (0x231)"), "I: the settle report names the missing frames");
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
  const ActuatorIssue before = read_diagnostics(hand).actuator_health[3].issue;
  std::this_thread::sleep_for(kAfterSettle);
  const Diagnostics diagnostics = read_diagnostics(hand);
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
  LogLines lines(LogLevel::Info);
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

  const Diagnostics diagnostics = read_diagnostics(hand);
  if (expect_fault) {
    check(diagnostics.lifecycle == HandLifecycle::Faulted, "K: StrictSafe faults on a lost tactile frame");
    check(diagnostics.error_code == error_code::kReceiveLost, "K: with E403");
  } else {
    check(diagnostics.lifecycle == HandLifecycle::Running, "K: Safe keeps running");
    const Link thumb = receive_link(hand, diagnostics, "thumb");
    check(thumb.status == CommsStatus::Lost && std::isnan(thumb.interval_ms),
          "K: the lost tactile frame is Lost with no interval");
    check(diagnostics.alert == Alert::Warn, "K: and is a warning");
    mock::set_frames(kAllFrames);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    run_with_watchdog("stop() [K]", kWatchdog, [&] { hand.stop(); });
  }
  run_with_watchdog("destroy() [K]", kWatchdog, [&] { manager.destroy(hand); });
  if (expect_fault) {
    check(!lines.has("tactile frames lost"), "K: a fault on a lost tactile frame writes no loss line of its own");
  } else {
    check(lines.has("tactile frames lost: thumb (0x231)"), "K: Safe writes the lost tactile frames");
    check(lines.has("tactile frames arriving again: thumb (0x231)"), "K: and the frames that came back");
  }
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
  check(warnings.has("frames not arriving: index (0x232)"), "L: the settle report names the missing frames");
  check(warnings.has("tactile frames lost: thumb (0x231)"), "L: a tactile frame lost in Connected is written");
}

// V. Tactile frames lost and back again and again, the repeats within 1 s counted in one line
void test_tactile_loss_repeats_are_counted()
{
  LogLines lines(LogLevel::Info);
  mock::set_mode(mock::Mode::Drives);
  HandManager manager;
  Hand hand = manager.create(make_config());

  run_with_watchdog("connect() [V]", kWatchdog, [&] { hand.connect(); });
  std::this_thread::sleep_for(kAfterSettle);

  // Each gap outlasts the 100 ms loss timeout by 100 ms, the three losses 500 ms apart at most
  for (int i = 0; i < 3; ++i) {
    mock::set_frames(kHandFrames);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    mock::set_frames(kAllFrames);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(1200));
  run_with_watchdog("destroy() [V]", kWatchdog, [&] { manager.destroy(hand); });

  int loss_lines = 0;
  for (const std::string& line : lines.lines) {
    if (line.find("tactile frames lost") != std::string::npos) ++loss_lines;
  }
  check(loss_lines == 1, "V: only the first loss is written");
  check(lines.has("tactile frames arriving again"), "V: and its return");
  check(lines.has("tactile frames repeated within 1 s: lost 2, restored 2"), "V: the later ones are counted");
}

// X. Tactile frames stop in Connected, then come back
void tactile_lost_while_connected(HandConfig config, bool expect_lines)
{
  LogLines lines(LogLevel::Info);
  mock::set_mode(mock::Mode::Drives);
  HandManager manager;
  Hand hand = manager.create(config);

  run_with_watchdog("connect() [X]", kWatchdog, [&] { hand.connect(); });
  std::this_thread::sleep_for(kAfterSettle);
  mock::set_frames(kHandFrames);
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  check(hand.get_lifecycle() == HandLifecycle::Connected, "X: a lost tactile frame never faults Connected");
  mock::set_frames(kAllFrames);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  run_with_watchdog("destroy() [X]", kWatchdog, [&] { manager.destroy(hand); });

  if (expect_lines) {
    check(lines.has("tactile frames lost: thumb (0x231)"), "X: StrictSafe in Connected writes the lost frames");
    check(lines.has("tactile frames arriving again: thumb (0x231)"), "X: and the frames that came back");
  } else {
    check(!lines.has("tactile frames lost"), "X: TactileExcluded writes no tactile loss");
    check(!lines.has("tactile frames arriving again"), "X: and no return");
  }
}

void test_tactile_lost_while_connected()
{
  HandConfig strict = make_config();
  strict.tactile_safety_policy = SafetyPolicy::StrictSafe;
  tactile_lost_while_connected(strict, true);

  HandConfig excluded = make_config();
  excluded.connection_mode = ConnectionMode::TactileExcluded;
  tactile_lost_while_connected(excluded, false);
}

// Error number of call after setup and the settle time, 0 = it went through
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

// M. run() and clear_fault() refuse what the policies forbid, staying Connected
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
  safe.tactile_safety_policy = SafetyPolicy::Safe;
  HandConfig strict = make_config();
  strict.actuator_safety_policy = SafetyPolicy::StrictSafe;
  HandConfig loose = make_config();
  loose.actuator_safety_policy = SafetyPolicy::LooseSafe;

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

// Diagnostics after errors in a run, refused set when set_command() then answers false
template <class Errors>
Diagnostics after_errors(SafetyPolicy policy, Errors&& errors, bool* refused = nullptr)
{
  mock::set_mode(mock::Mode::Drives);
  HandConfig config = make_config();
  config.actuator_safety_policy = policy;
  HandManager manager;
  Hand hand = manager.create(config);
  run_with_watchdog("connect() [N]", kWatchdog, [&] { hand.connect(); });
  run_with_watchdog("run() [N]", kWatchdog, [&] { hand.run(); });

  // The loop counts errors from the cycle after run() returns, an earlier one counting as present at the start
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  errors();
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  const Diagnostics diagnostics = read_diagnostics(hand);
  if (refused != nullptr) *refused = !hand.set_command(Idle{});
  if (diagnostics.lifecycle == HandLifecycle::Running) {
    run_with_watchdog("stop() [N]", kWatchdog, [&] { hand.stop(); });
  }
  run_with_watchdog("destroy() [N]", kWatchdog, [&] { manager.destroy(hand); });
  return diagnostics;
}

// actuators report code times times, cleared in between
void repeat_error(unsigned actuators, unsigned code, int times)
{
  for (int i = 0; i < times; ++i) {
    mock::set_error_code(actuators, code);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    mock::set_error_code(0, 0);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
  }
}

// N. A third counted error faults the hand with E507, one left uncleared with E506
void test_error_limit()
{
  constexpr unsigned kUnderVoltage = 0x3220;
  constexpr unsigned kOverCurrent  = 0x2310;
  LogLines lines(LogLevel::Info);

  bool refused = false;
  Diagnostics diagnostics =
      after_errors(SafetyPolicy::Safe, [] { repeat_error(1u << 2, kOverCurrent, 3); }, &refused);
  check(diagnostics.lifecycle == HandLifecycle::Faulted, "N: the third error of a run faults the hand");
  check(diagnostics.error_code == error_code::kErrorLimitReached, "N: with E507");
  check(diagnostics.actuator_health[2].issue == ActuatorIssue::ErrorLimitReached, "N: the actuator in error is marked");
  check(refused, "N: set_command() on the faulted hand answers false");
  check(lines.has("cannot set command: hand faulted (actuator error limit reached: 2 "),
        "N: the logged refusal names it");
  check(lines.has("actuator 2 OverCurrentError (0x2310), 2 of 3"), "N: the errors before the limit are counted");
  check(lines.has("\ncounted     2 OverCurrentError (0x2310), 2 OverCurrentError (0x2310),\n"
                     "            2 OverCurrentError (0x2310)\n"),
        "N: the fault record lists them with the one that reached the limit");

  diagnostics = after_errors(SafetyPolicy::Safe, [] { repeat_error(1u << 2, kUnderVoltage, 3); });
  check(diagnostics.lifecycle == HandLifecycle::Running, "N: Safe does not count UnderVoltage");
  diagnostics = after_errors(SafetyPolicy::StrictSafe, [] { repeat_error(1u << 2, kUnderVoltage, 3); });
  check(diagnostics.lifecycle == HandLifecycle::Faulted, "N: StrictSafe counts UnderVoltage");
  diagnostics = after_errors(SafetyPolicy::LooseSafe, [] { repeat_error(1u << 2, kOverCurrent, 3); });
  check(diagnostics.lifecycle == HandLifecycle::Running, "N: LooseSafe counts nothing");
  check(lines.has("actuator 2 repeated within 1 s: errors 2, clears 2, last OverCurrentError (0x2310)"),
        "N: errors repeating within a second are counted after the first one");

  diagnostics = after_errors(SafetyPolicy::Safe, [] { mock::set_error_code(0x7u, kOverCurrent); });
  check(diagnostics.lifecycle == HandLifecycle::Faulted, "N: three actuators in one cycle reach the limit at once");
  check(diagnostics.actuator_health[0].issue == ActuatorIssue::ErrorLimitReached &&
            diagnostics.actuator_health[2].issue == ActuatorIssue::ErrorLimitReached,
        "N: all of them are marked");

  diagnostics = after_errors(SafetyPolicy::Safe, [] { mock::set_drives_enable(false); });
  check(diagnostics.error_code == error_code::kErrorLimitReached, "N: enable losses without an error code count too");
  check(diagnostics.actuator_health[5].issue == ActuatorIssue::ErrorLimitReached, "N: and are marked");
  check(lines.has("\ncounted     0 EnableLost, 1 EnableLost, 2 EnableLost, 3 EnableLost,\n"),
        "N: the fault record lists all sixteen, wrapped");

  // The mock keeps the code up, as a drive whose reset does not take
  const auto stays = [](unsigned code, int ms) {
    return [code, ms] {
      mock::set_error_code(1u << 2, code);
      std::this_thread::sleep_for(std::chrono::milliseconds(ms));
    };
  };
  refused = false;
  diagnostics = after_errors(SafetyPolicy::Safe, stays(kOverCurrent, 200), &refused);
  check(diagnostics.error_code == error_code::kErrorClearFailed, "N: an error not cleared in 100 ms faults the hand, E506");
  check(diagnostics.actuator_health[2].issue == ActuatorIssue::ErrorClearFailed, "N: and marks the actuator");
  check(refused, "N: set_command() on the E506 hand answers false");
  check(lines.has("cannot set command: hand faulted (actuator errors not cleared: 2 OverCurrentError"),
        "N: the logged refusal names it");
  diagnostics = after_errors(SafetyPolicy::Safe, stays(kUnderVoltage, 500));
  check(diagnostics.lifecycle == HandLifecycle::Running, "N: Safe gives an UnderVoltage 1 s");
  diagnostics = after_errors(SafetyPolicy::Safe, stays(kUnderVoltage, 1200));
  check(diagnostics.error_code == error_code::kErrorClearFailed, "N: and faults on one that lasts longer");
  diagnostics = after_errors(SafetyPolicy::LooseSafe, stays(kOverCurrent, 200));
  check(diagnostics.lifecycle == HandLifecycle::Running, "N: LooseSafe has no recovery time");
}

// O. A homing whose drives never enable fails with E504 and returns to Connected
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
  const Diagnostics diagnostics = read_diagnostics(hand);
  check(code == error_code::kHomingFailed, "O: home() fails with E504");
  check(message.find("homing failed at (1/6) Enable") != std::string::npos, "O: the message names the phase");
  check(diagnostics.actuator_health[0].issue == ActuatorIssue::HomingEnableTimeout,
        "O: each actuator that did not enable is marked");
  check(diagnostics.lifecycle == HandLifecycle::Connected, "O: the failed home() returns to Connected");
  check(diagnostics.homing_state == HomingState::Failed, "O: homing_state is Failed");
  run_with_watchdog("destroy() [O]", kWatchdog, [&] { manager.destroy(hand); });
}

// Control word ids, the left hand's own and the right hand's
constexpr unsigned kLeftControlWord  = 0x213;
constexpr unsigned kRightControlWord = 0x113;

// Q. Another master refuses run() and home() in Connected, and faults a hand that commands
void test_other_master()
{
  const auto run = [](Hand& hand) { hand.run(); };
  const auto home = [](Hand& hand) { hand.home(); };
  const auto commanding = [] { mock::set_foreign_command(kLeftControlWord); };
  HandLifecycle after{};
  {
    LogLines debug(LogLevel::Debug);
    check(code_after(make_config(), commanding, run, after) == error_code::kOtherMaster,
          "Q: another master refuses run(), E307");
    check(after == HandLifecycle::Connected, "Q: the refused run() stays Connected");
    check(debug.has("cannot run hand: another master is commanding this hand on mock0"), "Q: run() names it");
    check(code_after(make_config(), commanding, home, after) == error_code::kOtherMaster,
          "Q: another master refuses home(), E307");
    check(after == HandLifecycle::Connected, "Q: the refused home() stays Connected");
    check(debug.has("cannot home hand: another master is commanding this hand on mock0"), "Q: home() names it");
  }

  // Only a recent command counts
  const auto went_quiet = [] {
    mock::set_foreign_command(kLeftControlWord);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    mock::set_foreign_command(0);
  };
  check(code_after(make_config(), went_quiet, run, after) == 0, "Q: a master that went quiet does not refuse run()");
  check(code_after(make_config(), [] { mock::set_foreign_command(kRightControlWord); }, run, after) == 0,
        "Q: the other side's command does not refuse run()");

  LogLines critical(LogLevel::Critical);
  mock::set_mode(mock::Mode::Drives);
  HandManager manager;
  Hand hand = manager.create(make_config());
  run_with_watchdog("connect() [Q]", kWatchdog, [&] { hand.connect(); });
  run_with_watchdog("run() [Q]", kWatchdog, [&] { hand.run(); });
  check(hand.get_lifecycle() == HandLifecycle::Running, "Q: premise, the hand is running");
  mock::set_foreign_command(kRightControlWord);
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  check(hand.get_lifecycle() == HandLifecycle::Running, "Q: the other side's command leaves it running");

  mock::set_foreign_command(kLeftControlWord);
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  const Diagnostics diagnostics = read_diagnostics(hand);
  check(diagnostics.lifecycle == HandLifecycle::Faulted, "Q: another master's command faults a running hand");
  check(diagnostics.error_code == error_code::kOtherMaster, "Q: with E307");
  check(mock::quick_stop_sent(), "Q: and the quick stop goes out");
  check(!hand.set_command(Idle{}), "Q: set_command() is then refused");
  run_with_watchdog("destroy() [Q]", kWatchdog, [&] { manager.destroy(hand); });
  check(critical.has("hand faulted (another master commanding this hand)"), "Q: the fault record names it");

  // Homing is a control session too
  mock::set_mode(mock::Mode::Drives);
  Hand homed = manager.create(make_config());
  run_with_watchdog("connect() [Q]", kWatchdog, [&] { homed.connect(); });
  std::this_thread::sleep_for(kAfterSettle);
  int code = 0;
  std::string message;
  std::thread homing([&] {
    try {
      homed.home();
    } catch (const Exception& error) {
      code = error.code();
      message = error.what();
    }
  });
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  mock::set_foreign_command(kLeftControlWord);
  homing.join();
  check(code == error_code::kOtherMaster, "Q: another master's command during homing faults with E307");
  check(message.find("cannot home hand: hand faulted (another master commanding this hand)") != std::string::npos,
        "Q: home() names the fault");
  run_with_watchdog("destroy() [Q]", kWatchdog, [&] { manager.destroy(homed); });
}

// R. The command's transmit interval, and the E404 of a TX stall after 100 ms or of a down interface at once
void test_transmit_health()
{
  LogLines critical(LogLevel::Critical);
  mock::set_mode(mock::Mode::Drives);
  HandManager manager;
  Hand hand = manager.create(make_config());
  run_with_watchdog("connect() [R]", kWatchdog, [&] { hand.connect(); });
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  check(transmit_link(hand, read_diagnostics(hand)).status == CommsStatus::Inactive,
        "R: the command is Inactive before any send");

  run_with_watchdog("run() [R]", kWatchdog, [&] { hand.run(); });
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  const Link sending = transmit_link(hand, read_diagnostics(hand));
  check(sending.status == CommsStatus::Ok && sending.interval_ms > 0.5F && sending.interval_ms < 10.0F,
        "R: the command is Ok and shows the time between its last two sends, about one 2 ms cycle");

  // Well under the 100 ms limit
  mock::set_send_errno(EAGAIN);
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  mock::set_send_errno(0);
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  check(hand.get_lifecycle() == HandLifecycle::Running, "R: a short TX stall leaves the hand running");
  check(transmit_link(hand, read_diagnostics(hand)).status == CommsStatus::Ok, "R: and the command is not lost");

  run_with_watchdog("stop() [R]", kWatchdog, [&] { hand.stop(); });
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  const Link stopped = transmit_link(hand, read_diagnostics(hand));
  check(stopped.status == CommsStatus::Inactive && std::isnan(stopped.interval_ms),
        "R: the command is Inactive with no interval once sending ends");

  run_with_watchdog("run() again [R]", kWatchdog, [&] { hand.run(); });
  check(hand.get_lifecycle() == HandLifecycle::Running, "R: premise, the hand is running again");
  mock::set_send_errno(EAGAIN);
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  const Diagnostics diagnostics = read_diagnostics(hand);
  check(diagnostics.lifecycle == HandLifecycle::Faulted, "R: a TX stall of 100 ms faults the hand");
  check(diagnostics.error_code == error_code::kTransmitFailed, "R: with E404");
  check(can_reconnect(diagnostics.error_code), "R: which reconnect() can clear");
  const Link stalled = transmit_link(hand, diagnostics);
  check(stalled.status == CommsStatus::Failed && std::isnan(stalled.interval_ms),
        "R: the stalled command is Failed with no interval");
  check(diagnostics.alert == Alert::Error, "R: and is an error");
  run_with_watchdog("destroy() [R]", kWatchdog, [&] { manager.destroy(hand); });
  check(critical.has("CAN TX failed (errno " + std::to_string(EAGAIN)), "R: the fault record names the errno");

  // A down interface fails the first send, with no wait
  mock::set_mode(mock::Mode::Drives);
  Hand down = manager.create(make_config());
  run_with_watchdog("connect() [R down]", kWatchdog, [&] { down.connect(); });
  run_with_watchdog("run() [R down]", kWatchdog, [&] { down.run(); });
  check(down.get_lifecycle() == HandLifecycle::Running, "R: premise, the second hand is running");
  mock::set_send_errno(ENETDOWN);
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  const Diagnostics failed = read_diagnostics(down);
  check(failed.lifecycle == HandLifecycle::Faulted && failed.error_code == error_code::kTransmitFailed,
        "R: a down interface faults the hand with E404 within 50 ms");
  const Link refused = transmit_link(down, failed);
  check(refused.status == CommsStatus::Failed && std::isnan(refused.interval_ms),
        "R: and the command is Failed with no interval, as after a stall");
  run_with_watchdog("destroy() [R down]", kWatchdog, [&] { manager.destroy(down); });
}

// S. Every cycle sends the mode and both targets, the control word only until the drives reach its state
void test_transmit_frames()
{
  constexpr unsigned kPositionId     = 0x211;
  constexpr unsigned kControlWordId  = 0x213;
  constexpr unsigned kHomingMethodId = 0x215;

  mock::set_mode(mock::Mode::Drives);
  HandManager manager;
  Hand hand = manager.create(make_config());
  run_with_watchdog("connect() [S]", kWatchdog, [&] { hand.connect(); });
  run_with_watchdog("run() [S]", kWatchdog, [&] { hand.run(); });
  check(hand.get_lifecycle() == HandLifecycle::Running, "S: premise, the hand is running");
  check(mock::send_attempts(kControlWordId) > 0, "S: enabling sends the control word");

  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  const unsigned control_settled  = mock::send_attempts(kControlWordId);
  const unsigned position_settled = mock::send_attempts(kPositionId);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  check(mock::send_attempts(kControlWordId) == control_settled, "S: enabled drives get no control word");
  check(mock::send_attempts(kPositionId) > position_settled + 20, "S: the targets go out every cycle");
  check(mock::send_attempts(kHomingMethodId) == 0, "S: no homing method frame is sent");

  mock::set_send_errno(EAGAIN);
  std::this_thread::sleep_for(std::chrono::milliseconds(5));
  const unsigned position_failing = mock::send_attempts(kPositionId);
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  check(mock::send_attempts(kPositionId) == position_failing, "S: a failed send ends that cycle's sending");
  mock::set_send_errno(0);
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  check(hand.get_lifecycle() == HandLifecycle::Running, "S: premise, the short stall leaves the hand running");

  const unsigned control_before_stop = mock::send_attempts(kControlWordId);
  run_with_watchdog("stop() [S]", kWatchdog, [&] { hand.stop(); });
  check(mock::send_attempts(kControlWordId) > control_before_stop, "S: stop() sends the control word");
  check(hand.get_lifecycle() == HandLifecycle::Connected, "S: and the stop is confirmed");
  run_with_watchdog("run() again [S]", kWatchdog, [&] { hand.run(); });
  check(hand.get_lifecycle() == HandLifecycle::Running, "S: the drives enable again after the stop");
  run_with_watchdog("stop() again [S]", kWatchdog, [&] { hand.stop(); });
  run_with_watchdog("destroy() [S]", kWatchdog, [&] { manager.destroy(hand); });
}

// T. A CST command sends the measured position as the position target, so a switch to CSP holds still
void test_cst_position_target()
{
  constexpr std::int32_t kMeasured = 5000;
  mock::set_mode(mock::Mode::Drives);
  mock::set_position_count(kMeasured);
  HandConfig config = make_config();
  config.auto_home = false;
  HandCore core(config);
  const Status connected = core.connect();
  const Status running = connected.ok() ? core.run() : connected;
  check(running.ok(), "T: premise, connect() and run() on the mock drives");
  if (running.ok()) {
    test::HandCoreTestPeer::mark_homed(core);
    check(core.set_command(Idle{}).ok(), "T: premise, Idle is accepted");
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    check(mock::last_target_position(0) == kMeasured && mock::last_target_position(15) == kMeasured,
          "T: the position target is the measured position");
    (void)core.stop();
  }
  core.close();
}

// U. One hand frame stops while running: 0x124 has its own 500 ms window, the other frames keep 100 ms
void status_word_loss_window(unsigned stopped, std::chrono::milliseconds first, bool faulted_first,
                             std::chrono::milliseconds second)
{
  mock::set_mode(mock::Mode::Drives);
  HandManager manager;
  Hand hand = manager.create(make_config());
  run_with_watchdog("connect() [U]", kWatchdog, [&] { hand.connect(); });
  run_with_watchdog("run() [U]", kWatchdog, [&] { hand.run(); });
  check(hand.get_lifecycle() == HandLifecycle::Running, "U: premise, the hand is running");

  mock::set_frames(kAllFrames & ~stopped);
  std::this_thread::sleep_for(first);
  Diagnostics diagnostics = read_diagnostics(hand);
  if (!faulted_first) {
    check(diagnostics.lifecycle == HandLifecycle::Running, "U: 0x124 missing for 300 ms keeps the hand running");
    check(receive_link(hand, diagnostics, "status").status == CommsStatus::Ok, "U: and is not Lost yet");
    std::this_thread::sleep_for(second);
    diagnostics = read_diagnostics(hand);
  }
  check(diagnostics.lifecycle == HandLifecycle::Faulted, "U: the missing frame faults the hand in its window");
  check(diagnostics.error_code == error_code::kReceiveLost, "U: with E403");
  run_with_watchdog("destroy() [U]", kWatchdog, [&] { manager.destroy(hand); });
}

void test_status_word_loss_window()
{
  using std::chrono::milliseconds;
  status_word_loss_window(kStatusFrame, milliseconds(300), false, milliseconds(400));
  status_word_loss_window(0x001, milliseconds(300), true, milliseconds(0));  // 0x121 keeps the 100 ms window
}

// Shortest mode-to-effort span over 100 cycles with each send taking busy_ns
std::int64_t command_span_ns(std::int64_t busy_ns)
{
  mock::set_send_busy_ns(busy_ns);
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  (void)mock::take_shortest_command_span_ns();
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  const std::int64_t span_ns = mock::take_shortest_command_span_ns();
  std::printf("W: sends of %lld us, shortest mode-to-effort span %lld us\n", static_cast<long long>(busy_ns / 1000),
              static_cast<long long>(span_ns / 1000));
  return span_ns;
}

// W. The 300 us frame gaps run on a schedule from the first send, each frame still a bus time apart
void test_frame_gap_schedule()
{
  mock::set_mode(mock::Mode::Drives);
  HandConfig config = make_config();
  config.auto_home = false;
  HandCore core(config);
  const Status connected = core.connect();
  const Status running = connected.ok() ? core.run() : connected;
  check(running.ok(), "W: premise, connect() and run() on the mock drives");
  if (running.ok()) {
    // Scheduled: position at 339 us, effort at 771 us, done at 971 us plus wake latency
    // A gap after each send never takes under 1200 us
    check(command_span_ns(200000) < 1180000, "W: a slow send does not push the later frames back");
    // Position 400 us after mode starts, effort a 64-byte frame time and margin after position: about 1570 us
    check(command_span_ns(400000) >= 1500000, "W: a frame sent late still waits a bus time after the one before");
    mock::set_send_busy_ns(0);
    (void)core.stop();
  }
  core.close();
}

// Set in shared memory by a forked child once its quick stop went out
std::atomic<int>* g_child_saw_quick_stop = nullptr;

// Forks a child that runs a hand and then calls end
// prepare runs in the child before the hand exists
template <class Prepare, class End>
pid_t start_child(Prepare&& prepare, End&& end)
{
  g_child_saw_quick_stop->store(0);
  const pid_t pid = fork();
  if (pid != 0) return pid;

  // A group of its own, with the test as the parent outside it. Without a terminal, as in CI, the group
  // of the test is orphaned and the kernel drops SIGTSTP for it, so Ctrl+Z would never stop the child
  setpgid(0, 0);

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

// P. An abrupt end of a running program sends the quick stop first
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

  // The app handles SIGINT, the child exits nonzero if a quick stop went out
  status = wait_child(start_child([] { std::signal(SIGINT, [](int) {}); },
                                  [] {
                                    kill(getpid(), SIGINT);
                                    std::this_thread::sleep_for(std::chrono::milliseconds(200));
                                    _exit(mock::quick_stop_sent() ? 3 : 0);
                                  }));
  check(WIFEXITED(status) && WEXITSTATUS(status) == 0, "P: a SIGINT the app handles is left to the app");
}

}  // namespace

// Forks, so it runs with no hand left in this process to fork along
void test_abrupt_end_in_shared_memory()
{
  void* shared = mmap(nullptr, sizeof(std::atomic<int>), PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0);
  g_child_saw_quick_stop = new (shared) std::atomic<int>(0);
  test_abrupt_end_stops_first();
}

struct Scenario
{
  const char* name;
  void (*run)();
};

// ctest runs each by name in its own process, CMakeLists.txt listing the same names
const Scenario kScenarios[] = {
    {"full_lifecycle_bounded", test_full_lifecycle_bounded},
    {"destroy_while_running_bounded", test_destroy_while_running_bounded},
    {"silence_connect_bounded", test_silence_connect_bounded},
    {"unconfirmed_stop_faults", test_unconfirmed_stop_faults},
    {"host_allocation_while_running", test_host_allocation_while_running},
    {"no_quick_stop_after_link_loss", test_no_quick_stop_after_link_loss},
    {"realtime_setup_in_connection_info_only", test_realtime_setup_in_connection_info_only},
    {"missing_tactile_frames_refuse_connect", test_missing_tactile_frames_refuse_connect},
    {"loose_tactile_connects_without_tactile", test_loose_tactile_connects_without_tactile},
    {"silent_actuator_is_no_response", test_silent_actuator_is_no_response},
    {"tactile_lost_while_running", test_tactile_lost_while_running},
    {"tactile_only_reads_what_comes", test_tactile_only_reads_what_comes},
    {"tactile_loss_repeats_are_counted", test_tactile_loss_repeats_are_counted},
    {"tactile_lost_while_connected", test_tactile_lost_while_connected},
    {"start_checks", test_start_checks},
    {"error_limit", test_error_limit},
    {"homing_failure_marks_actuators", test_homing_failure_marks_actuators},
    {"other_master", test_other_master},
    {"transmit_health", test_transmit_health},
    {"transmit_frames", test_transmit_frames},
    {"cst_position_target", test_cst_position_target},
    {"status_word_loss_window", test_status_word_loss_window},
    {"frame_gap_schedule", test_frame_gap_schedule},
    {"abrupt_end_stops_first", test_abrupt_end_in_shared_memory},
};

// Fails unless the names given are exactly the scenarios, so a scenario missing from CMakeLists.txt is caught
int expect_names(int argc, char** argv)
{
  std::vector<std::string> given(argv + 2, argv + argc);
  int mismatches = 0;
  for (const Scenario& scenario : kScenarios) {
    if (std::find(given.begin(), given.end(), scenario.name) == given.end()) {
      std::printf("FAIL: scenario %s is not registered with ctest\n", scenario.name);
      ++mismatches;
    }
  }
  for (const std::string& name : given) {
    const auto same = [&](const Scenario& scenario) { return name == scenario.name; };
    if (std::none_of(std::begin(kScenarios), std::end(kScenarios), same)) {
      std::printf("FAIL: ctest names %s, which is no scenario\n", name.c_str());
      ++mismatches;
    }
  }
  return mismatches;
}

// No argument runs every scenario in order, a name runs that one, --expect checks the registered names
int main(int argc, char** argv)
{
  if (argc > 1 && std::string(argv[1]) == "--expect") {
    return expect_names(argc, argv);
  }
  bool found = false;
  for (const Scenario& scenario : kScenarios) {
    if (argc > 1 && argv[1] != std::string(scenario.name)) {
      continue;
    }
    found = true;
    scenario.run();
  }
  if (!found) {
    std::printf("FAIL: no scenario named %s\n", argv[1]);
    return 1;
  }

  if (g_failures == 0) {
    std::printf("liveness_test: PASS\n");
  }
  return g_failures;
}
