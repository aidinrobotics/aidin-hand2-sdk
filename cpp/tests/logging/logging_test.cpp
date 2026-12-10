// Logging: the run's log file and its line format, the callback record, log_at() and the refusal log
// A folder that cannot be written is one warning, not an exception

#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <aidin_hand2/logging/logging.hpp>

#include "logging/log.hpp"

using namespace aidin_hand2;

namespace
{

int g_failures = 0;

void check(bool ok, const char* what)
{
  if (!ok) { std::printf("  FAIL: %s\n", what); ++g_failures; }
}

// The one .log file in the folder, empty when there is none or more than one
std::filesystem::path only_log_file(const std::filesystem::path& directory)
{
  std::vector<std::filesystem::path> found;
  for (const auto& entry : std::filesystem::directory_iterator(directory)) {
    if (entry.path().extension() == ".log") found.push_back(entry.path());
  }
  return found.size() == 1 ? found[0] : std::filesystem::path();
}

std::string read_file(const std::filesystem::path& path)
{
  std::ifstream file(path);
  std::stringstream buffer;
  buffer << file.rdbuf();
  return buffer.str();
}

}  // namespace

int main()
{
  const std::filesystem::path directory = std::filesystem::absolute("logging_test_output");
  std::filesystem::remove_all(directory);
  set_log_directory(directory.string());

  // The log file
  log_info(HandSide::Left, "lifecycle sample");
  log_warn(HandSide::Left, 504, "coded warning sample");
  flush_log();

  const std::filesystem::path log_file = only_log_file(directory);
  check(!log_file.empty(), "one log file in the folder");
  const std::string name = log_file.filename().string();
  const std::string pid_suffix = "_" + std::to_string(getpid()) + ".log";
  check(name.rfind("logging_test_", 0) == 0, "the file name starts with the program");
  check(name.size() > pid_suffix.size() && name.compare(name.size() - pid_suffix.size(), pid_suffix.size(), pid_suffix) == 0,
        "the file name ends with the pid");
  const std::string content = read_file(log_file);
  check(content.find("[aidin_hand2]") != std::string::npos, "tag in output");
  check(content.find("lifecycle sample") != std::string::npos, "info written");
  check(content.find("[left] [E504] coded warning sample") != std::string::npos,
        "coded warning = [side] [E<code>] message");

  // The callback record
  std::vector<LogRecord> received;
  set_log_callback([&received](const LogRecord& record) { received.push_back(record); });
  const auto before = std::chrono::system_clock::now();
  log_debug(HandSide::Left, "callback debug sample");
  log_warn(HandSide::Right, 403, "callback warn sample");
  const auto after = std::chrono::system_clock::now();
  check(received.size() == 2, "callback received both");
  if (received.size() == 2) {
    check(received[0].level == LogLevel::Debug, "debug level");
    check(received[0].logger == "aidin_hand2.left", "logger names the hand");
    check(received[0].code == 0, "no code");
    check(received[0].message == "callback debug sample", "message without the prefix");
    check(received[0].time >= before && received[0].time <= after, "time is when it was logged");
    check(received[1].level == LogLevel::Warn && received[1].logger == "aidin_hand2.right", "warn on the right");
    check(received[1].code == 403 && received[1].message == "callback warn sample", "code apart from the message");
  }

  // log_at() keeps the time it was given
  received.clear();
  const std::int64_t given = 1'700'000'000'123'456'789;
  log_at(LogLevel::Info, given, HandSide::Left, 0, "timed sample");
  check(received.size() == 1 &&
            std::chrono::duration_cast<std::chrono::nanoseconds>(received[0].time.time_since_epoch()).count() == given,
        "log_at() keeps its time");

  // take_rejection(): a new code at once, the same code once per 10 s with the count left out
  constexpr std::int64_t kSecond = 1'000'000'000;
  RejectionLog rejections;
  std::uint64_t left_out = 99;
  int taken = 0;
  for (std::int64_t i = 0; i < 5000; ++i) {
    if (take_rejection(rejections, kSecond + i * 2'000'000, 205, left_out)) ++taken;
  }
  check(taken == 1 && left_out == 0, "a refusal repeating at 500 Hz is taken once in 10 s");
  check(take_rejection(rejections, 11 * kSecond, 205, left_out) && left_out == 4999,
        "10 s later it is taken again with the count left out");
  check(take_rejection(rejections, 11 * kSecond + 1, 403, left_out) && left_out == 0,
        "another code is taken at once");

  // log_rejection(): the level from the code, the count after the message
  std::vector<LogRecord> rejected;
  set_log_callback([&rejected](const LogRecord& record) { rejected.push_back(record); });
  log_rejection(HandSide::Left, 205, "cannot set command: not homed", 4999);
  log_rejection(HandSide::Left, 107, "joint impedance stiffness", 0);
  log_rejection(HandSide::Left, 207, "hand is destroyed", 0);
  log_rejection(HandSide::Left, 901, "unexpected", 0);
  check(rejected.size() == 4 && rejected[0].level == LogLevel::Info && rejected[0].code == 205 &&
            rejected[0].message == "cannot set command: not homed (4999 more since the last line)",
        "a hand that was not ready is info, with the count left out");
  check(rejected.size() == 4 && rejected[1].level == LogLevel::Warn && rejected[1].message == "joint impedance stiffness" &&
            rejected[2].level == LogLevel::Warn && rejected[3].level == LogLevel::Warn,
        "a wrong argument, a destroyed hand and an unexpected failure are warnings");

  // The callback replaced and cleared, and the file switched off
  std::vector<LogRecord> replaced;
  set_log_callback([&replaced](const LogRecord& record) { replaced.push_back(record); });
  log_info(HandSide::Left, "after replace");
  check(received.size() == 1, "old callback detached after replace");
  check(replaced.size() == 1 && replaced[0].message == "after replace", "new callback attached");
  set_log_callback(nullptr);
  log_info(HandSide::Left, "after unset");
  check(replaced.size() == 1, "callback detached after nullptr");

  set_log_to_file(false);
  log_info(HandSide::Left, "not in the file");
  flush_log();
  check(read_file(log_file).find("not in the file") == std::string::npos, "set_log_to_file(false) stops the file");
  set_log_to_file(true);

  // A folder that cannot be written
  std::vector<LogRecord> warnings;
  set_log_callback([&warnings](const LogRecord& record) {
    if (record.level == LogLevel::Warn) warnings.push_back(record);
  });
  set_log_directory("/proc/aidin_hand2_cannot_write");
  log_info(HandSide::Left, "into a folder that cannot be made");
  log_info(HandSide::Left, "and once more");
  check(warnings.size() == 1, "one warning for a folder that cannot be written");
  check(warnings.size() == 1 && warnings[0].message.find("log file off") == 0 && warnings[0].logger == "aidin_hand2",
        "the warning is the SDK's");
  set_log_callback(nullptr);

  std::filesystem::remove_all(directory);
  std::printf("logging test: %s\n", g_failures == 0 ? "OK" : "FAIL");
  return g_failures == 0 ? 0 : 1;
}
