// Purpose: logging wiring smoke, the public functions, the file sink, the callback sink and the
//   line format
// Method: the formatted line is read from the file sink, which always keeps Debug

#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <utility>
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

}  // namespace

int main()
{
  // Each channel written to the file sink, flushed and read back
  const char* log_path = "logging_test_output.log";
  std::remove(log_path);
  set_log_to_file(log_path);

  log_info(HandSide::Left, "lifecycle sample");
  log_warn(HandSide::Left, 504, "coded warning sample");
  flush_log();

  std::ifstream file(log_path);
  check(file.good(), "log file created");
  std::stringstream buffer;
  buffer << file.rdbuf();
  const std::string content = buffer.str();

  check(content.find("[aidin_hand2]") != std::string::npos, "tag in output");
  check(content.find("lifecycle sample") != std::string::npos, "info written");
  check(content.find("[left] [E504] coded warning sample") != std::string::npos,
        "coded warning = [side] [E<code>] message");

  std::remove(log_path);

  // The callback takes the level and the body without the pattern, from Debug up
  std::vector<std::pair<LogLevel, std::string>> received;
  set_log_callback([&received](LogLevel level, const std::string& message) {
    received.emplace_back(level, message);
  });

  log_debug(HandSide::Left, "callback debug sample");
  log_warn(HandSide::Left, "callback warn sample");
  check(received.size() == 2, "callback received both");
  check(received.size() == 2 && received[0].first == LogLevel::Debug, "callback debug level");
  check(received.size() == 2 && received[0].second == "[left] callback debug sample",
        "callback body without the formatter pattern");
  check(received.size() == 2 && received[1].first == LogLevel::Warn, "callback warn level");

  // A second call replaces the callback, and the old one gets nothing more
  std::vector<std::pair<LogLevel, std::string>> replaced;
  set_log_callback([&replaced](LogLevel level, const std::string& message) {
    replaced.emplace_back(level, message);
  });
  log_info(HandSide::Left, "after replace");
  check(received.size() == 2, "old callback detached after replace");
  check(replaced.size() == 1 && replaced[0].second == "[left] after replace", "new callback attached");

  // nullptr clears it
  set_log_callback(nullptr);
  log_info(HandSide::Left, "after unset");
  check(replaced.size() == 1, "callback detached after nullptr");

  std::printf("logging test: %s\n", g_failures == 0 ? "OK" : "FAIL");
  return g_failures == 0 ? 0 : 1;
}
