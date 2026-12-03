#pragma once

#include <cstdint>
#include <string>

#include <aidin_hand2/logging/logging.hpp>
#include <aidin_hand2/types/config.hpp>
#include <aidin_hand2/types/error.hpp>

// Internal log API. The control loop's events reach it through the logging thread, which passes
// the time each one happened at

namespace aidin_hand2
{

// The HandSide argument prefixes the message with "[left] " or "[right] "
// The code overloads put "[E<code>] " after it, as in "[left] [E404] communication lost"
void log_debug(HandSide side, const std::string& message);
void log_debug(HandSide side, std::uint16_t code, const std::string& message);

void log_info(HandSide side, const std::string& message);

void log_warn(HandSide side, const std::string& message);
void log_warn(HandSide side, std::uint16_t code, const std::string& message);

void log_critical(HandSide side, const std::string& message);
void log_critical(HandSide side, std::uint16_t code, const std::string& message);

// Logs at a given CLOCK_REALTIME time, code 0 for none
void log_at(LogLevel level, std::int64_t realtime_nanoseconds, HandSide side, std::uint16_t code,
            const std::string& message);

}  // namespace aidin_hand2
