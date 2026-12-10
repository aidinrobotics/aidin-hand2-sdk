// connect() logs a Connection Info block on the move to Connected, line for line
#include <cstdio>
#include <string>

#include <aidin_hand2/logging/logging.hpp>
#include <aidin_hand2/types/config.hpp>
#include <aidin_hand2/version.hpp>

#include "hand_core/hand_core.hpp"

using namespace aidin_hand2;

namespace aidin_hand2::test
{
// Reaches HandCore private members, a friend in hand_core.hpp
struct HandCoreTestPeer {
  static void set_realtime(HandCore& core, int fifo_priority, int running_cpu, const std::string& allowed_cpus,
                           bool memory_locked)
  {
    core.realtime_report_.fifo_priority = fifo_priority;
    core.realtime_report_.running_cpu   = running_cpu;
    core.realtime_report_.allowed_cpus  = allowed_cpus;
    core.realtime_report_.memory_locked = memory_locked;
  }
  static void set_error(HandCore& core, std::size_t actuator)
  {
    DiagnosticsSnapshot diagnostics{};
    diagnostics.actuator_health[actuator].actuator_error_code = ActuatorErrorCode::OverCurrentError;
    core.diagnostics_buffer_.write(diagnostics);
  }
  // Ends in Disconnected, where the destructor has nothing to stop
  static void log_connected(HandCore& core)
  {
    core.transition_to(HandLifecycle::Connected);
    core.lifecycle_.store(HandLifecycle::Disconnected);
  }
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

// A whole line, from its first column
bool has_line(const std::string& text, const std::string& line)
{
  return text.find("\n" + line + "\n") != std::string::npos;
}

HandConfig left_gen2()
{
  HandConfig config{"can0", HandSide::Left, HandModel::Gen2};
  config.auto_home = true;
  return config;
}

// The message the connect log hands to a log callback, and the warnings logged with it
std::string connect_log(const HandConfig& config, int fifo_priority, int running_cpu,
                        const std::string& allowed_cpus, bool memory_locked, int error_actuator,
                        std::string* warnings = nullptr)
{
  std::string captured;
  set_log_callback([&captured, warnings](const LogRecord& record) {
    if (record.message.rfind("connected\n", 0) == 0) captured = record.message;
    if (warnings != nullptr && record.level == LogLevel::Warn) *warnings += record.message + "\n";
  });
  {
    HandCore core(config);
    test::HandCoreTestPeer::set_realtime(core, fifo_priority, running_cpu, allowed_cpus, memory_locked);
    if (error_actuator >= 0) test::HandCoreTestPeer::set_error(core, static_cast<std::size_t>(error_actuator));
    test::HandCoreTestPeer::log_connected(core);
  }
  set_log_callback(nullptr);
  return captured;
}

void test_block()
{
  const std::string expected =
      std::string("connected\n") +
      std::string(26, '-') + " Connection Info " + std::string(25, '-') + "\n" +
      "side        left\n" +
      "model       gen2\n" +
      "interface   can0\n" +
      "rate        500 Hz\n" +
      "mode        tactile_included\n" +
      "safety      actuator safe, tactile safe\n" +
      "auto_home   on\n" +
      "scheduler   SCHED_FIFO 90\n" +
      "cpu         3\n" +
      "affinity    0-3,8\n" +
      "memory      locked\n" +
      "actuators   16\n" +
      "disabled    0\n" +
      "errors      0\n" +
      "sdk         " + kVersionString + "\n" +
      std::string(68, '-');
  const std::string text = connect_log(left_gen2(), 90, 3, "0-3,8", true, -1);
  check(text == expected, "the block for a left Gen2 hand under SCHED_FIFO");
  if (text != expected) std::printf("got:\n%s\nexpected:\n%s\n", text.c_str(), expected.c_str());
}

void test_variants()
{
  HandConfig config = left_gen2();
  config.hand_side          = HandSide::Right;
  config.hand_model         = HandModel::Gen2B;
  config.auto_home          = false;
  config.rt_cpu_affinity    = 2;
  config.disabled_actuators = {3, 7};
  config.connection_mode        = ConnectionMode::TactileExcluded;
  config.actuator_safety_policy = SafetyPolicy::StrictSafe;
  config.tactile_safety_policy = SafetyPolicy::LooseSafe;
  std::string warnings;
  const std::string text = connect_log(config, 0, 3, "2", false, 5, &warnings);
  check(has_line(text, "side        right"), "right side");
  check(has_line(text, "model       gen2b"), "Gen2B as gen2b");
  check(has_line(text, "mode        tactile_excluded"), "TactileExcluded as tactile_excluded");
  check(has_line(text, "safety      actuator strict_safe, tactile loose_safe"), "each safety policy");
  check(has_line(text, "auto_home   off"), "auto_home off");
  check(has_line(text, "scheduler   SCHED_OTHER"), "no SCHED_FIFO");
  check(has_line(text, "affinity    2"), "an affinity");
  check(warnings.find("rt_cpu_affinity") == std::string::npos, "no warning for an applied affinity");
  check(has_line(text, "memory      not locked"), "an unlocked loop");
  check(has_line(text, "disabled    2"), "disabled count");
  check(has_line(text, "errors      1"), "actuator error count");
}

void test_affinity_not_applied()
{
  HandConfig config = left_gen2();
  config.rt_cpu_affinity = 40;
  std::string warnings;
  const std::string text = connect_log(config, 90, 3, "0-27", true, -1, &warnings);
  check(has_line(text, "affinity    0-27"), "the CPUs the loop got, not the field");
  check(warnings.find("rt_cpu_affinity 40 not applied, the control loop runs on CPUs 0-27") != std::string::npos,
        "a warning for an affinity not applied");
}

}  // namespace

int main()
{
  test_block();
  test_variants();
  test_affinity_not_applied();
  std::printf("connection_info_test: %s\n", g_failures == 0 ? "PASS" : "FAIL");
  return g_failures;
}
