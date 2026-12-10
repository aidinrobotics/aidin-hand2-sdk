#pragma once

#include <cstdint>
#include <string>

#include <aidin_hand2/types/error.hpp>
#include <aidin_hand2/types/error_codes.hpp>

#include "logging/log.hpp"

namespace aidin_hand2
{

namespace error_code
{
// A call ended by stop(), disconnect() or destroy() from another thread, which returns without throwing
constexpr std::uint16_t kInterrupted = 203;
}  // namespace error_code

// Failure result returned by internal calls
struct Status {
  // A number from error_codes.hpp, 0 on success
  std::uint16_t code{0};
  std::string message{};

  [[nodiscard]] bool ok() const noexcept
  {
    return code == 0;
  }
};

// Throwing does not log, HandCore writes the Debug record of a failure from 3xx up
// A failure about one hand reads "[left] [E<code>] <message>"
[[noreturn]] inline void throw_error(HandSide side, std::uint16_t code, const std::string& message)
{
  throw Exception(side, code, message);
}

// For a failure that is about no single hand, as in destroy_all()
[[noreturn]] inline void throw_error(std::uint16_t code, const std::string& message)
{
  throw Exception(code, message);
}

inline void throw_if_error(HandSide side, const Status& status)
{
  if (!status.ok()) {
    throw_error(side, status.code, status.message);
  }
}

// Builds "cannot <action>: unexpected failure (<detail>)"
inline std::string unexpected_failure(const char* action, const char* detail)
{
  return std::string("cannot ") + action + ": unexpected failure (" + detail + ")";
}

// Rethrows an Exception as is, wraps anything else as E901 and writes it at Debug
// action is the "<action>" of a "cannot <action>: " message
template <class Callable>
auto guard_boundary(HandSide side, const char* action, Callable&& callable) -> decltype(callable())
{
  try {
    return callable();
  } catch (const Exception&) {
    throw;
  } catch (const std::exception& unexpected) {
    const std::string message = unexpected_failure(action, unexpected.what());
    log_debug(side, error_code::kUnexpectedException, message);
    throw_error(side, error_code::kUnexpectedException, message);
  } catch (...) {
    const std::string message = unexpected_failure(action, "unknown exception");
    log_debug(side, error_code::kUnexpectedException, message);
    throw_error(side, error_code::kUnexpectedException, message);
  }
}

// The same without the Debug record, for a call that spans both hands as destroy_all() does
template <class Callable>
auto guard_boundary(const char* action, Callable&& callable) -> decltype(callable())
{
  try {
    return callable();
  } catch (const Exception&) {
    throw;
  } catch (const std::exception& unexpected) {
    throw_error(error_code::kUnexpectedException, unexpected_failure(action, unexpected.what()));
  } catch (...) {
    throw_error(error_code::kUnexpectedException, unexpected_failure(action, "unknown exception"));
  }
}

}  // namespace aidin_hand2
