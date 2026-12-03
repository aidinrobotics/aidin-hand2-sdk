#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

// The bundled spdlog in cpp/third_party, header-only with its own fmt, whatever an including
// project defines
#undef SPDLOG_COMPILED_LIB
#undef SPDLOG_SHARED_LIB
#undef SPDLOG_FMT_EXTERNAL
#undef SPDLOG_FMT_EXTERNAL_HO
#undef SPDLOG_USE_STD_FORMAT

#include <spdlog/common.h>
#include <spdlog/details/file_helper.h>
#include <spdlog/pattern_formatter.h>
#include <spdlog/sinks/base_sink.h>

// Also declares stderr_color_sink_mt
#include <spdlog/sinks/stdout_color_sinks.h>

#include <aidin_hand2/logging/logging.hpp>

// spdlog wiring for logging.cpp, kept out of the API file

namespace aidin_hand2::log_sinks
{

// %E.%F is epoch seconds.nanoseconds, %* is the custom flag below
inline constexpr const char* kConsolePattern = "[%E.%F] [aidin_hand2] %^%*%$ %v";
inline constexpr const char* kFilePattern    = "[%E.%F] [aidin_hand2] [%l] %v";

// A fault storm writes about 200 KiB/s, so one file holds well over an hour of it
inline constexpr std::size_t kLogFileMaxBytes = std::size_t{1} << 30;

// The folder is kept under the smaller of these
inline constexpr std::uintmax_t kLogFolderMaxBytes   = std::uintmax_t{4} << 30;
inline constexpr std::uintmax_t kLogFolderDiskDivisor = 10;

inline spdlog::level::level_enum to_spdlog_level(LogLevel level)
{
  switch (level) {
    case LogLevel::Trace: return spdlog::level::trace;
    case LogLevel::Debug: return spdlog::level::debug;
    case LogLevel::Info: return spdlog::level::info;
    case LogLevel::Warn: return spdlog::level::warn;
    case LogLevel::Error: return spdlog::level::err;
    case LogLevel::Critical: return spdlog::level::critical;
    case LogLevel::Off: return spdlog::level::off;
  }
  return spdlog::level::info;
}

// Renders "[level]" padded on the right so messages start at the same column
class BracketedLevelFlag : public spdlog::custom_flag_formatter
{
 public:
  void format(const spdlog::details::log_msg& message, const std::tm&,
              spdlog::memory_buf_t& destination) override
  {
    // Width of "[critical]"
    constexpr std::size_t kFieldWidth = 10;
    const auto level_name = spdlog::level::to_string_view(message.level);
    destination.push_back('[');
    destination.append(level_name.data(), level_name.data() + level_name.size());
    destination.push_back(']');
    for (std::size_t written = level_name.size() + 2; written < kFieldWidth; ++written) {
      destination.push_back(' ');
    }
  }
  std::unique_ptr<custom_flag_formatter> clone() const override
  {
    return spdlog::details::make_unique<BracketedLevelFlag>();
  }
};

// The run's own log file, opened at its first line and followed by a new one past
// kLogFileMaxBytes. A file that cannot be opened leaves one warning for the caller to log, and
// the sink stays quiet until the folder or the switch changes
class RunFileSink : public spdlog::sinks::base_sink<std::mutex>
{
 public:
  RunFileSink();

  void set_enabled(bool enabled);
  void set_directory(const std::string& directory);

  // The warning a failed open left, empty when none, taken once
  [[nodiscard]] std::string take_report();

 protected:
  void sink_it_(const spdlog::details::log_msg& message) override;
  void flush_() override;

 private:
  // Opens the next file of this run, false when it cannot
  bool open_next_file();

  std::string directory_;
  bool enabled_{true};
  bool failed_{false};
  std::string report_;

  // "<program>_<time>_<pid>", fixed for the run, and the files of it written so far
  std::string run_name_;
  int file_count_{0};

  spdlog::details::file_helper file_;
  bool open_{false};
};

struct LoggerState {
  // Guards the console level and switch, which live in the console sink
  std::mutex mutex;
  std::shared_ptr<spdlog::sinks::stderr_color_sink_mt> console_sink;
  std::shared_ptr<RunFileSink> file_sink;
  LogLevel console_level{LogLevel::Info};
  bool console_enabled{true};

  // Stays the one slot for the process, so changing it never touches a sink list another thread
  // is logging through
  std::mutex callback_mutex;
  LogCallback callback;

  LoggerState();
};

inline LoggerState& logger_state()
{
  static LoggerState state;
  return state;
}

}  // namespace aidin_hand2::log_sinks
