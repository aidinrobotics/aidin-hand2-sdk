#pragma once

#include <array>
#include <cstdint>
#include <string>

#include <aidin_hand2/types/description.hpp>
#include <aidin_hand2/types/diagnostics.hpp>
#include <aidin_hand2/types/error.hpp>

#include <aidin_hand2/types/state.hpp>
#include "types/realtime_event.hpp"
#include "types/status.hpp"

// Whether a call is accepted now, and the words of its refusal or failure

namespace aidin_hand2
{

// ---------------------------------- Action ----------------------------------

// One row of the rule table in action_check.cpp
enum class HandAction {
  Connect,
  Disconnect,
  ClearFault,
  Run,
  Stop,
  Home,
  SetCommand,
  SetTactileBias,
  ResetTactileBias,
};

// E207, one message whichever call met the destroyed hand, as the caller knows which call it made
[[nodiscard]] Status hand_destroyed();

// Check the action is possible now
// The table is read against requested, so a requested stop refuses a command before the drives
// confirm it. observed only carries the fault, which dominates every request
// fault_code is the cause of an observed Faulted, refused with that number
[[nodiscard]] Status check_action_allowed(HandAction action, HandLifecycle requested,
                                          HandLifecycle observed, bool destroyed,
                                          std::uint16_t fault_code, bool homed);

// ---------------------------- Message rendering -----------------------------

// Builds ", last RX error: conflicting command" from a canfd::DecodeResult, empty for the rest
// The other anomalies do not tell why the frames stopped
[[nodiscard]] std::string receive_anomaly_suffix(std::int32_t decode_result);

// Builds " (errno <number>: <system message>)" from the errno of the failed CAN send
[[nodiscard]] std::string transmit_errno_suffix(std::int32_t transmit_errno);

// Builds "0x" and four uppercase hex digits
[[nodiscard]] std::string to_hex16(std::uint16_t value);

// Builds "<name>, <name>" from a frame mask, bit i being canfd::StateFrame i
[[nodiscard]] std::string frame_list(std::uint16_t mask);

// The event of a Faulted cause in the words of its log line, empty for code 0
[[nodiscard]] std::string fault_phrase(std::uint16_t fault_code);

// The reason a stop ended in Faulted, in the words of a "cannot <action>: " message
[[nodiscard]] std::string stop_failure_reason(std::uint16_t fault_code);

// Builds "<index>,<index>" from the actuators that failed homing, or "none"
[[nodiscard]] std::string failed_actuator_list(const std::array<bool, kActuatorCount>& failed);

// Builds "homing failed at stage <stage>:" plus " <index>={status <hex>, pos <count>}" per actuator
[[nodiscard]] std::string homing_debug_detail(const char* stage,
                                              const std::array<bool, kActuatorCount>& failed,
                                              const std::array<std::uint16_t, kActuatorCount>& status,
                                              const std::array<std::int32_t, kActuatorCount>& position);

// Builds "<index> <name>, <index> <name>" from the actuators reporting an error, empty when none
[[nodiscard]] std::string actuator_error_list(const Diagnostics& diagnostics,
                                              const std::array<bool, kActuatorCount>& disabled);

}  // namespace aidin_hand2