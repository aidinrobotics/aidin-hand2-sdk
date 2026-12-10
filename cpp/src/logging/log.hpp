#pragma once

#include <cstdint>
#include <mutex>
#include <string>

#include <aidin_hand2/logging/logging.hpp>
#include <aidin_hand2/types/config.hpp>
#include <aidin_hand2/types/error.hpp>

// Internal log API
// RT events reach it through the logging thread with the time they happened

namespace aidin_hand2
{

// The HandSide argument prefixes the message with "[left] " or "[right] "
// The code overloads put "[E<code>] " after it
void log_debug(HandSide side, const std::string& message);
void log_debug(HandSide side, std::uint16_t code, const std::string& message);

void log_info(HandSide side, const std::string& message);

void log_warn(HandSide side, const std::string& message);
void log_warn(HandSide side, std::uint16_t code, const std::string& message);

void log_critical(HandSide side, const std::string& message);
void log_critical(HandSide side, std::uint16_t code, const std::string& message);

// Logs at a CLOCK_REALTIME time, 0 = now, code 0 for none
void log_at(LogLevel level, std::int64_t realtime_nanoseconds, HandSide side, std::uint16_t code,
            const std::string& message);

// The refusals of one set_*() call, thinned by take_rejection()
struct RejectionLog {
  std::mutex mutex;

  // The code last logged, 0 before the first
  std::uint16_t code{0};
  std::int64_t logged_nanoseconds{0};
  std::uint64_t left_out{0};
};

// True when a refusal is to be logged: a code other than the last one at once, the same code at
// most once every 10 s, left_out then holding the refusals not logged since the last line
// Decides without allocating, so the message is built only for a refusal that is logged
// At a steady clock time, 0 = now
[[nodiscard]] bool take_rejection(RejectionLog& log, std::int64_t steady_nanoseconds, std::uint16_t code,
                                  std::uint64_t& left_out);

// Logs a refusal take_rejection() let through
// Warn when the calling code or the SDK was wrong, Info when the hand was not ready
void log_rejection(HandSide side, std::uint16_t code, const std::string& message, std::uint64_t left_out);

}  // namespace aidin_hand2
