#include <aidin_hand2/logging/logging.hpp>

#include <errno.h>
#include <pwd.h>
#include <signal.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include "logging/log.hpp"
#include "logging/log_sinks.hpp"

// The definitions of the public logging.hpp, the internal log.hpp and the parts of log_sinks.hpp
// not inline there, under the Public API, Internal API and Run file sink banners below

namespace aidin_hand2
{

namespace
{

namespace fs = std::filesystem;
using namespace log_sinks;

// The console and file logger, and the callback logger for lines of no hand
constexpr const char* kSdkLogger = "aidin_hand2";

// "aidin_hand2.left" or "aidin_hand2.right"
const char* logger_name(HandSide side);

// Hands one line to the console, the file and the callback, each by its own level
void dispatch(LogLevel level, std::chrono::system_clock::time_point time, const char* logger,
              const char* prefix, std::uint16_t code, const std::string& message);

// ~/.aidin_hand/log, under the HOME of the user running the program
std::string default_directory();

// "<program>_<YYYYmmdd-HHMMSS>_<pid>", the start of every file name of this run
std::string run_name();

// Whether a file name is one of ours, and the pid of the run that wrote it
bool parse_log_name(const std::string& file_name, long& pid);

// Removes the oldest files of runs that have ended until the folder fits its limit
void remove_old_logs(const fs::path& directory);

}  // namespace

// -------------------------------- Public API --------------------------------

void set_log_level(LogLevel level)
{
  LoggerState& state = logger_state();
  std::lock_guard<std::mutex> lock(state.mutex);
  state.console_level = level;
  if (state.console_enabled) {
    state.console_sink->set_level(to_spdlog_level(level));
  }
}

void set_log_to_console(bool enabled)
{
  LoggerState& state = logger_state();
  std::lock_guard<std::mutex> lock(state.mutex);
  state.console_enabled = enabled;
  state.console_sink->set_level(enabled ? to_spdlog_level(state.console_level) : spdlog::level::off);
}

void set_log_to_file(bool enabled)
{
  logger_state().file_sink->set_enabled(enabled);
}

void set_log_directory(const std::string& path)
{
  logger_state().file_sink->set_directory(path);
}

void set_log_callback(LogCallback callback)
{
  LoggerState& state = logger_state();
  std::lock_guard<std::mutex> lock(state.callback_mutex);
  state.callback = std::move(callback);
}

void flush_log()
{
  LoggerState& state = logger_state();
  state.console_sink->flush();
  state.file_sink->flush();
}

// ------------------------------- Internal API -------------------------------

void log_debug(HandSide side, const std::string& message)
{
  log_at(LogLevel::Debug, 0, side, 0, message);
}

void log_debug(HandSide side, std::uint16_t code, const std::string& message)
{
  log_at(LogLevel::Debug, 0, side, code, message);
}

void log_info(HandSide side, const std::string& message)
{
  log_at(LogLevel::Info, 0, side, 0, message);
}

void log_warn(HandSide side, const std::string& message)
{
  log_at(LogLevel::Warn, 0, side, 0, message);
}

void log_warn(HandSide side, std::uint16_t code, const std::string& message)
{
  log_at(LogLevel::Warn, 0, side, code, message);
}

void log_critical(HandSide side, const std::string& message)
{
  log_at(LogLevel::Critical, 0, side, 0, message);
}

void log_critical(HandSide side, std::uint16_t code, const std::string& message)
{
  log_at(LogLevel::Critical, 0, side, code, message);
}

void log_at(LogLevel level, std::int64_t realtime_nanoseconds, HandSide side, std::uint16_t code,
            const std::string& message)
{
  const auto time = realtime_nanoseconds == 0
                        ? std::chrono::system_clock::now()
                        : std::chrono::system_clock::time_point(std::chrono::duration_cast<std::chrono::system_clock::duration>(
                              std::chrono::nanoseconds(realtime_nanoseconds)));
  dispatch(level, time, logger_name(side), detail::hand_prefix(side), code, message);
}

bool take_rejection(RejectionLog& log, std::int64_t steady_nanoseconds, std::uint16_t code,
                    std::uint64_t& left_out)
{
  constexpr std::int64_t kSameCodeIntervalNs = 10'000'000'000;
  const std::int64_t now =
      steady_nanoseconds != 0
          ? steady_nanoseconds
          : std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch())
                .count();

  std::lock_guard<std::mutex> lock(log.mutex);
  if (code == log.code && now - log.logged_nanoseconds < kSameCodeIntervalNs) {
    ++log.left_out;
    return false;
  }
  left_out = code == log.code ? log.left_out : 0;
  log.code = code;
  log.logged_nanoseconds = now;
  log.left_out = 0;
  return true;
}

void log_rejection(HandSide side, std::uint16_t code, const std::string& message, std::uint64_t left_out)
{
  const bool wrong_call = code / 100 == 1 || code / 100 == 9 || code == error_code::kHandDestroyed;
  log_at(wrong_call ? LogLevel::Warn : LogLevel::Info, 0, side, code,
         left_out == 0 ? message : message + " (" + std::to_string(left_out) + " more since the last line)");
}

// ------------------------------- Run file sink ------------------------------

namespace log_sinks
{

LoggerState::LoggerState()
{
  console_sink = std::make_shared<spdlog::sinks::stderr_color_sink_mt>();
  console_sink->set_level(spdlog::level::info);
  auto console_formatter = std::make_unique<spdlog::pattern_formatter>();
  console_formatter->add_flag<BracketedLevelFlag>('*').set_pattern(kConsolePattern);
  console_sink->set_formatter(std::move(console_formatter));

  file_sink = std::make_shared<RunFileSink>();
  file_sink->set_level(spdlog::level::debug);
  file_sink->set_pattern(kFilePattern);
}

RunFileSink::RunFileSink() : directory_(default_directory()), run_name_(run_name()) {}

void RunFileSink::set_enabled(bool enabled)
{
  std::lock_guard<std::mutex> lock(mutex_);
  enabled_ = enabled;
  failed_  = false;
  if (!enabled && open_) {
    file_.close();
    open_ = false;
  }
}

void RunFileSink::set_directory(const std::string& directory)
{
  std::lock_guard<std::mutex> lock(mutex_);
  directory_  = directory;
  failed_     = false;
  file_count_ = 0;
  if (open_) {
    file_.close();
    open_ = false;
  }
}

std::string RunFileSink::take_report()
{
  std::lock_guard<std::mutex> lock(mutex_);
  return std::exchange(report_, std::string());
}

void RunFileSink::sink_it_(const spdlog::details::log_msg& message)
{
  if (!enabled_ || failed_) return;
  if (!open_ && !open_next_file()) return;
  spdlog::memory_buf_t formatted;
  formatter_->format(message, formatted);
  try {
    file_.write(formatted);
  } catch (const spdlog::spdlog_ex& failure) {
    failed_ = true;
    report_ = std::string("log file off, cannot write ") + failure.what();
    return;
  }
  // The next line opens the next file
  if (file_.size() >= kLogFileMaxBytes) {
    file_.close();
    open_ = false;
  }
}

void RunFileSink::flush_()
{
  if (open_) file_.flush();
}

bool RunFileSink::open_next_file()
{
  try {
    const fs::path directory(directory_);
    fs::create_directories(directory);
    if (file_count_ == 0) remove_old_logs(directory);
    ++file_count_;
    const std::string name =
        run_name_ + (file_count_ == 1 ? std::string() : "_" + std::to_string(file_count_)) + ".log";
    file_.open((directory / name).string(), false);
    open_ = true;
    return true;
  } catch (const std::exception& failure) {
    failed_ = true;
    report_ = "log file off, cannot write in " + directory_ + " (" + failure.what() + ")";
    return false;
  }
}

}  // namespace log_sinks

// --------------------------------- Helpers ----------------------------------

namespace
{

const char* logger_name(HandSide side)
{
  return side == HandSide::Left ? "aidin_hand2.left" : "aidin_hand2.right";
}

void dispatch(LogLevel level, std::chrono::system_clock::time_point time, const char* logger,
              const char* prefix, std::uint16_t code, const std::string& message)
{
  LoggerState& state = logger_state();
  const std::string text = std::string(prefix) + (code == 0 ? message : detail::coded_message(code, message));
  const spdlog::details::log_msg line(time, spdlog::source_loc{}, kSdkLogger, to_spdlog_level(level), text);
  if (state.console_sink->should_log(line.level)) state.console_sink->log(line);
  if (state.file_sink->should_log(line.level)) state.file_sink->log(line);
  if (level >= LogLevel::Debug) {
    std::lock_guard<std::mutex> lock(state.callback_mutex);
    // A throwing callback must not fail the call or the thread that logged
    try {
      if (state.callback) state.callback(LogRecord{level, time, logger, code, message});
    } catch (...) {
    }
  }

  // A warning and above reach the disk at once
  if (line.level >= spdlog::level::warn) {
    state.console_sink->flush();
    state.file_sink->flush();
  }

  // The file sink cannot log its own failure while it holds its lock
  if (const std::string report = state.file_sink->take_report(); !report.empty()) {
    dispatch(LogLevel::Warn, std::chrono::system_clock::now(), kSdkLogger, "", 0, report);
  }
}

std::string default_directory()
{
  const char* home = std::getenv("HOME");
  if (home == nullptr || *home == '\0') {
    const passwd* user = getpwuid(getuid());
    home = user != nullptr ? user->pw_dir : "/tmp";
  }
  return std::string(home) + "/.aidin_hand/log";
}

std::string run_name()
{
  const std::time_t now = std::time(nullptr);
  std::tm local{};
  localtime_r(&now, &local);
  char stamp[32];
  std::strftime(stamp, sizeof(stamp), "%Y%m%d-%H%M%S", &local);
  return std::string(program_invocation_short_name) + "_" + stamp + "_" + std::to_string(getpid());
}

bool parse_log_name(const std::string& file_name, long& pid)
{
  // YYYYmmdd-HHMMSS
  constexpr std::size_t kStampLength = 15;
  if (file_name.size() < 4 || file_name.compare(file_name.size() - 4, 4, ".log") != 0) return false;
  const auto digits = [&file_name](std::size_t from, std::size_t count) {
    for (std::size_t i = from; i < from + count; ++i) {
      if (file_name[i] < '0' || file_name[i] > '9') return false;
    }
    return true;
  };
  // "_<stamp>_<pid>" may follow a program name that has underscores of its own
  for (std::size_t at = file_name.find('_'); at != std::string::npos; at = file_name.find('_', at + 1)) {
    const std::size_t stamp = at + 1;
    const std::size_t after = stamp + kStampLength;
    if (after + 1 >= file_name.size()) break;
    if (!digits(stamp, 8) || file_name[stamp + 8] != '-' || !digits(stamp + 9, 6) || file_name[after] != '_') {
      continue;
    }
    std::size_t end = after + 1;
    while (end < file_name.size() && file_name[end] >= '0' && file_name[end] <= '9') ++end;
    if (end == after + 1) return false;
    pid = std::stol(file_name.substr(after + 1, end - after - 1));
    return true;
  }
  return false;
}

void remove_old_logs(const fs::path& directory)
{
  std::error_code error;
  std::uintmax_t limit = kLogFolderMaxBytes;
  const fs::space_info space = fs::space(directory, error);
  if (!error) limit = std::min(limit, space.capacity / kLogFolderDiskDivisor);

  struct LogFile {
    fs::path path;
    fs::file_time_type written;
    std::uintmax_t size;
    bool removable;
  };
  std::vector<LogFile> files;
  std::uintmax_t total = 0;
  for (fs::directory_iterator entry(directory, error), end; !error && entry != end; entry.increment(error)) {
    long pid = 0;
    if (!entry->is_regular_file(error) || !parse_log_name(entry->path().filename().string(), pid)) continue;
    const std::uintmax_t size = entry->file_size(error);
    if (error) continue;
    total += size;
    // Files of a live run are kept, a pid this user cannot signal counting as live
    const bool running = pid == static_cast<long>(getpid()) ||
                         kill(static_cast<pid_t>(pid), 0) == 0 || errno == EPERM;
    files.push_back({entry->path(), entry->last_write_time(error), size, !running});
  }
  std::sort(files.begin(), files.end(),
            [](const LogFile& a, const LogFile& b) { return a.written < b.written; });
  for (const LogFile& file : files) {
    if (total <= limit) break;
    if (file.removable && fs::remove(file.path, error)) total -= file.size;
  }
}

}  // namespace

}  // namespace aidin_hand2
