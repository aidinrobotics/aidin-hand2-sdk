#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include <aidin_hand2/types/description.hpp>
#include <aidin_hand2/types/diagnostics.hpp>
#include <aidin_hand2/types/error.hpp>

#include <aidin_hand2/types/state.hpp>
#include "types/hand_snapshot.hpp"
#include "types/realtime_event.hpp"
#include "types/status.hpp"

// Whether a call is accepted now, the words of its refusal or failure, and the log blocks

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

// Builds "<name>, <name>" from a frame mask, bit i being canfd::StateFrame i
[[nodiscard]] std::string frame_list(std::uint16_t mask);

// The event of a Faulted cause in the words of its log line, empty for code 0
[[nodiscard]] std::string fault_phrase(std::uint16_t fault_code);

// The reason a stop ended in Faulted, in the words of a "cannot <action>: " message
[[nodiscard]] std::string stop_failure_reason(std::uint16_t fault_code);

// Builds "<index>,<index>" from the marked actuators, or "none"
[[nodiscard]] std::string actuator_list(const std::array<bool, kActuatorCount>& marked);

// Builds "<index> <name>, <index> <name>" from the actuators reporting an error, empty when none
[[nodiscard]] std::string actuator_error_list(const DiagnosticsSnapshot& diagnostics,
                                              const std::array<bool, kActuatorCount>& disabled);

// Builds "<name> (0x<code>)", the name for people and the hex for the drive manual, "None" for 0
[[nodiscard]] std::string actuator_error_text(ActuatorErrorCode code);

// -------------------------------- Log blocks --------------------------------

// The rule opening a block with its title centred in dashes, and the rule closing it
[[nodiscard]] std::string block_title(const char* title);
[[nodiscard]] std::string block_end();

// One row of a block, the key padded to the value column
[[nodiscard]] std::string block_row(std::string key, const std::string& value);

// The Diagnostics block of a fault record and of a failed call's Debug record
// counted holds this run's counted errors in count order, its row left out when empty
[[nodiscard]] std::string diagnostics_text(const DiagnosticsSnapshot& diagnostics,
                                           const std::array<bool, kActuatorCount>& disabled,
                                           const std::vector<std::string>& counted);

}  // namespace aidin_hand2