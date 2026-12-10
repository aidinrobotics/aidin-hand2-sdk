#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

// CiA402 status word tests and control word rules, with no transport
// CiA402 is implementation vocabulary and is never exposed on the public API

namespace aidin_hand2
{

// -------------------------------- Status word -------------------------------

namespace status_word
{
constexpr std::uint16_t kReadyToSwitchOn  = 1u << 0;
constexpr std::uint16_t kSwitchedOn       = 1u << 1;
constexpr std::uint16_t kOperationEnabled = 1u << 2;
constexpr std::uint16_t kFault            = 1u << 3;

// Active low: 1 normally, 0 while quick stop is running
constexpr std::uint16_t kQuickStopActive  = 1u << 5;

// Homing bits, meaningful only in homing mode
// bit12 is 0 while running and 1 from completion until Operation Enabled is re-entered
constexpr std::uint16_t kHomingAttained = 1u << 12;
constexpr std::uint16_t kHomingError    = 1u << 13;

// A CiA402 state is matched on all its state bits at once
constexpr std::uint16_t kStateBits            = 0x6F;
constexpr std::uint16_t kReadyToSwitchOnBits  = 0x21;
constexpr std::uint16_t kSwitchedOnBits       = 0x23;
constexpr std::uint16_t kOperationEnabledBits = 0x27;

// The one Operation Enabled test, shared by ActuatorStatus::enabled and the run() wait
inline bool is_operation_enabled(std::uint16_t status)
{
  return (status & kStateBits) == kOperationEnabledBits;
}

// True when every actuator not disabled and without an error code is Operation Enabled
// False when every actuator not disabled has an error code, true when all are disabled
template <std::size_t N>
inline bool enable_settled(const std::array<std::uint16_t, N>& status,
                           const std::array<std::uint16_t, N>& error_code,
                           const std::array<bool, N>& disabled)
{
  bool any_present = false;
  bool any_enabled = false;
  for (std::size_t actuator_index = 0; actuator_index < N; ++actuator_index) {
    if (disabled[actuator_index]) continue;
    any_present = true;
    if (error_code[actuator_index] != 0) continue;
    if (!is_operation_enabled(status[actuator_index])) return false;
    any_enabled = true;
  }
  return !any_present || any_enabled;
}
}  // namespace status_word

// ------------------------------- Control word -------------------------------

namespace control_word
{
// Clearing the active-low bit2 requests the quick stop
constexpr std::uint16_t kQuickStop             = 0x02;

constexpr std::uint16_t kShutdown              = 0x06;
constexpr std::uint16_t kSwitchOn              = 0x07;
constexpr std::uint16_t kEnableOperation       = 0x0F;

// kEnableOperation plus bit4, which starts the homing
constexpr std::uint16_t kEnableOperationHoming = 0x1F;

// Applied on a rising edge of bit7
constexpr std::uint16_t kFaultReset            = 0x80;
}  // namespace control_word

// Every mode but Enable sends a fixed control word
enum class ControlWordMode {
  // Walks the CiA402 ladder from the status word
  Enable,

  // Disable Operation when sent in Operation Enabled
  SwitchOn,

  Homing,
  Shutdown,

  // Stops the drive and leaves it torque-free in Switch On Disabled
  QuickStop
};

// Picks one actuator's control word for this cycle
inline std::uint16_t compute_control_word(ControlWordMode mode, std::uint16_t status,
                                          std::uint16_t last_control_word)
{
  if (mode == ControlWordMode::Homing)    return control_word::kEnableOperationHoming;
  if (mode == ControlWordMode::SwitchOn)  return control_word::kSwitchOn;
  if (mode == ControlWordMode::Shutdown)  return control_word::kShutdown;
  if (mode == ControlWordMode::QuickStop) return control_word::kQuickStop;

  // A fault alternates kFaultReset and kShutdown for the bit7 rising edge
  if (status & status_word::kFault) {
    return (last_control_word == control_word::kFaultReset) ? control_word::kShutdown
                                                            : control_word::kFaultReset;
  }
  if (status & (status_word::kOperationEnabled | status_word::kSwitchedOn)) return control_word::kEnableOperation;
  if (status & status_word::kReadyToSwitchOn)                               return control_word::kSwitchOn;
  return control_word::kShutdown;
}

// Whether one drive is in the state its control word leads to, so the word need not go out again
// A faulted drive holds no torque, which is what a stop or a shutdown asks for
inline bool control_word_reached(std::uint16_t control_word, std::uint16_t status)
{
  const std::uint16_t state = status & status_word::kStateBits;
  const bool fault = (status & status_word::kFault) != 0;
  switch (control_word) {
    case control_word::kEnableOperation:
    case control_word::kEnableOperationHoming: return status_word::is_operation_enabled(status);
    case control_word::kSwitchOn:              return state == status_word::kSwitchedOnBits;
    case control_word::kShutdown:              return fault || state == status_word::kReadyToSwitchOnBits;
    case control_word::kQuickStop:             return fault || (status & status_word::kQuickStopActive) == 0;
    default:                                   return !fault;
  }
}

}  // namespace aidin_hand2
