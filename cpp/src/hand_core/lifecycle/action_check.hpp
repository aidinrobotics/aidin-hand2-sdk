#pragma once

#include <array>
#include <cstdint>
#include <optional>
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

// One message for every call on a destroyed hand
[[nodiscard]] Status hand_destroyed();

// Check the action is possible now, the table read against requested
// fault_code is the cause of an observed Faulted, refused with that number
[[nodiscard]] Status check_action_allowed(HandAction action, HandLifecycle requested,
                                          HandLifecycle observed, bool destroyed,
                                          std::uint16_t fault_code, bool homed);

// The number check_action_allowed() refuses with, 0 when allowed, decided without allocating
[[nodiscard]] std::uint16_t action_refusal(HandAction action, HandLifecycle requested,
                                           HandLifecycle observed, bool destroyed,
                                           std::uint16_t fault_code, bool homed) noexcept;

// The message of a number action_refusal() returned
[[nodiscard]] std::string action_refusal_message(HandAction action, std::uint16_t code);

// Refuses a model the hand reported other than the configured one (E111), nullopt passes
[[nodiscard]] Status check_hand_model(const char* operation, HandModel configured,
                                      const std::optional<HandModel>& reported);

// ---------------------------- Message rendering -----------------------------

// Builds ", last RX error: conflicting command" for ConflictingCommand, empty for the rest
[[nodiscard]] std::string receive_anomaly_suffix(std::int32_t decode_result);

// Builds " (errno <number>: <system message>)" from the errno of the failed CAN send
[[nodiscard]] std::string transmit_errno_suffix(std::int32_t transmit_errno);

// Builds "<name> (0x<id>), <name> (0x<id>)" from a frame mask, bit i being canfd::StateFrame i
// The ids are the CAN ids on that side
[[nodiscard]] std::string frame_list(std::uint16_t mask, HandSide side);

// The event of a Faulted cause in the words of its log line, empty for code 0
[[nodiscard]] std::string fault_phrase(std::uint16_t fault_code);

// The reason a stop ended in Faulted, in the words of a "cannot <action>: " message
[[nodiscard]] std::string stop_failure_reason(std::uint16_t fault_code);

// Builds "<index>,<index>" from the marked actuators, or "none"
[[nodiscard]] std::string actuator_list(const std::array<bool, kActuatorCount>& marked);

// Builds "<index> <name>, ..." from each actuator in error and not disabled, empty when none
[[nodiscard]] std::string actuator_error_list(const DiagnosticsSnapshot& diagnostics,
                                              const std::array<bool, kActuatorCount>& disabled);

// Builds "<name> (0x<code>)", "None" for ActuatorErrorCode::None
[[nodiscard]] std::string actuator_error_text(ActuatorErrorCode code);

// -------------------------------- Log blocks --------------------------------

// The rule opening a block with its title centred in dashes, and the rule closing it
[[nodiscard]] std::string block_title(const char* title);
[[nodiscard]] std::string block_end();

// One row of a block, the key padded to the value column
[[nodiscard]] std::string block_row(std::string key, const std::string& value);

// The Diagnostics block of a fault record and of a failed call's Debug record
// counted holds this run's counted errors in count order, its row left out when empty
// The frame rows carry the CAN ids on that side, and the command row a dash
[[nodiscard]] std::string diagnostics_text(const DiagnosticsSnapshot& diagnostics,
                                           const std::array<bool, kActuatorCount>& disabled,
                                           const std::vector<std::string>& counted, HandSide side);

}  // namespace aidin_hand2