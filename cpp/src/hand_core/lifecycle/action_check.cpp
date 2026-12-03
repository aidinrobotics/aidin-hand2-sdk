#include "hand_core/lifecycle/action_check.hpp"

#include <system_error>

#include "hand_core/comms/canfd/protocol.hpp"

namespace aidin_hand2
{

namespace
{

// ------------------------------- Action table -------------------------------

// One bit per lifecycle value, so allowed_states is an OR of them and the test is one AND
constexpr unsigned bit(HandLifecycle state) { return 1U << static_cast<unsigned>(state); }

// kActionTable and kActionPhrase are fixed to this size
constexpr std::size_t kActionCount = static_cast<std::size_t>(HandAction::ResetTactileBias) + 1;

// A rejection's number and the text appended to "cannot <action>: ", empty where never used
struct Reason {
  std::uint16_t code;
  const char*   text;
};

// One rule per action
struct ActionRule {
  // Lifecycle bits that allow this action
  unsigned allowed_states;

  Reason disconnected_reason;
  Reason other_reason;
};

// Lifecycle bits
constexpr unsigned kDisc  = bit(HandLifecycle::Disconnected);
constexpr unsigned kConn  = bit(HandLifecycle::Connected);
constexpr unsigned kRun   = bit(HandLifecycle::Running);
constexpr unsigned kFault = bit(HandLifecycle::Faulted);

// Rejection reasons, named only so the table columns line up
constexpr Reason kNever            {0, nullptr};
constexpr Reason kAlreadyConnected {error_code::kAlreadyConnected, "already connected"};
constexpr Reason kNotConnected     {error_code::kNotConnected, "not connected"};
constexpr Reason kNotRunning       {error_code::kNotRunning, "not running"};
constexpr Reason kHandRunning      {error_code::kHandRunning, "running"};

// Row order is HandAction order
// Only Disconnect and ClearFault survive Faulted, the one closing and the other recovering
// Connect, Disconnect, Run and Stop also accept the state that already satisfies their
// postcondition, where the method no-ops instead of rejecting a caller who asked for what it has
constexpr ActionRule kActionTable[kActionCount] = {
    // action    allowed_states                  disconnected_reason  other_reason
    /*Connect*/  {kDisc | kConn,                 kNever,              kAlreadyConnected},
    /*Disconn*/  {kDisc | kConn | kRun | kFault, kNever,              kNever},
    /*ClrFault*/ {kConn | kFault,                kNotConnected,       kHandRunning},
    /*Run*/      {kConn | kRun,                  kNotConnected,       kNever},
    /*Stop*/     {kConn | kRun,                  kNotConnected,       kNever},
    /*Home*/     {kConn | kRun,                  kNotConnected,       kNever},
    /*SetCmd*/   {kRun,                          kNotConnected,       kNotRunning},
    /*SetBias*/  {kConn | kRun,                  kNotConnected,       kNever},
    /*RstBias*/  {kConn | kRun,                  kNotConnected,       kNever},
};

// Same index as kActionTable
constexpr const char* kActionPhrase[kActionCount] = {
    "connect hand",
    "disconnect hand",
    "clear fault",
    "run hand",
    "stop hand",
    "home hand",
    "set command",
    "set tactile bias",
    "reset tactile bias",
};

// Builds "cannot <action>: <reason>"
Status reject(HandAction action, std::uint16_t code, const std::string& reason)
{
  return {code,
          std::string("cannot ") + kActionPhrase[static_cast<std::size_t>(action)] + ": " + reason};
}

Status reject(HandAction action, const Reason& reason)
{
  return reject(action, reason.code, reason.text);
}

}  // namespace

// ---------------------------------- Action ----------------------------------

Status hand_destroyed()
{
  return {error_code::kHandDestroyed, "cannot use hand: hand is destroyed"};
}

Status check_action_allowed(HandAction action, HandLifecycle requested, HandLifecycle observed,
                            bool destroyed, std::uint16_t fault_code, bool homed)
{
  if (destroyed) {
    return hand_destroyed();
  }

  const ActionRule& rule = kActionTable[static_cast<std::size_t>(action)];

  // A fault is observed, never requested, and only an action that lists Faulted survives it
  // The refusal carries the cause, and a Faulted with none recorded is an SDK bug
  if (observed == HandLifecycle::Faulted) {
    if ((rule.allowed_states & bit(HandLifecycle::Faulted)) != 0U) {
      return {};
    }
    const std::string cause = fault_phrase(fault_code);
    return reject(action, fault_code == 0 ? error_code::kInternalError : fault_code,
                  cause.empty() ? "hand faulted" : "hand faulted (" + cause + ")");
  }

  if ((rule.allowed_states & bit(requested)) == 0U) {
    return reject(action, requested == HandLifecycle::Disconnected ? rule.disconnected_reason
                                                                   : rule.other_reason);
  }

  // A command needs a confirmed enable, not just a request: the drives may not have followed
  if (action == HandAction::SetCommand && observed != HandLifecycle::Running) {
    return reject(action, rule.other_reason);
  }

  // A target has no physical meaning before homing, and Idle passes require_homed false
  if (action == HandAction::SetCommand && !homed) {
    return reject(action, error_code::kNotHomed, "not homed");
  }
  return {};
}

// ---------------------------- Message rendering -----------------------------

std::string receive_anomaly_suffix(std::int32_t decode_result)
{
  if (static_cast<canfd::DecodeResult>(decode_result) == canfd::DecodeResult::ConflictingCommand) {
    return ", last RX error: conflicting command";
  }
  return "";
}

std::string transmit_errno_suffix(std::int32_t transmit_errno)
{
  if (transmit_errno <= 0) return "";
  return " (errno " + std::to_string(transmit_errno) + ": " +
         std::generic_category().message(transmit_errno) + ")";
}

std::string to_hex16(std::uint16_t value)
{
  static const char digits[] = "0123456789ABCDEF";
  std::string out = "0x0000";
  for (int nibble = 0; nibble < 4; ++nibble) out[5 - nibble] = digits[(value >> (nibble * 4)) & 0xF];
  return out;
}

std::string frame_list(std::uint16_t mask)
{
  std::string list;
  for (std::size_t frame_index = 0; frame_index < canfd::kStateFrameCount; ++frame_index) {
    if (!(mask & (1U << frame_index))) continue;
    if (!list.empty()) list += ", ";
    list += canfd::to_string(static_cast<canfd::StateFrame>(frame_index));
  }
  return list;
}

std::string fault_phrase(std::uint16_t fault_code)
{
  switch (fault_code) {
    case 0:                                  return "";
    case error_code::kQuickStopUnconfirmed:  return "quick stop not confirmed";
    case error_code::kReceiveLost:           return "communication lost";
    case error_code::kTransmitFailed:        return "CAN TX failed";
    case error_code::kQuickStopTimeout:      return "quick stop timed out";
    case error_code::kErrorLimitReached:     return "actuator error limit reached";
    case error_code::kControlLoopTerminated: return "control loop terminated";
    default:                                 break;
  }
  // The rest are the steps of a clear_fault() that failed and left the hand Faulted
  return "fault clear failed";
}

std::string stop_failure_reason(std::uint16_t fault_code)
{
  if (fault_code == error_code::kQuickStopTimeout) {
    return "actuators did not reach quick stop within 1000 ms";
  }
  if (fault_code == error_code::kQuickStopUnconfirmed) {
    return "quick stop not confirmed (CAN communication failed)";
  }
  return "hand faulted (" + fault_phrase(fault_code) + ")";
}

std::string failed_actuator_list(const std::array<bool, kActuatorCount>& failed)
{
  std::string list;
  for (std::size_t actuator_index = 0; actuator_index < kActuatorCount; ++actuator_index) {
    if (!failed[actuator_index]) continue;
    if (!list.empty()) list += ",";
    list += std::to_string(actuator_index);
  }
  return list.empty() ? "none" : list;
}

std::string homing_debug_detail(const char* stage,
                                const std::array<bool, kActuatorCount>& failed,
                                const std::array<std::uint16_t, kActuatorCount>& status,
                                const std::array<std::int32_t, kActuatorCount>& position)
{
  std::string detail = std::string("homing failed at stage ") + stage + ":";
  for (std::size_t actuator_index = 0; actuator_index < kActuatorCount; ++actuator_index) {
    if (!failed[actuator_index]) continue;
    detail += " " + std::to_string(actuator_index) + "={status " + to_hex16(status[actuator_index]) +
              ", pos " + std::to_string(position[actuator_index]) + "}";
  }
  return detail;
}

std::string actuator_error_list(const Diagnostics& diagnostics,
                                const std::array<bool, kActuatorCount>& disabled)
{
  std::string list;
  for (std::size_t i = 0; i < kActuatorCount; ++i) {
    const ActuatorErrorCode code = diagnostics.actuator_health[i].actuator_error_code;
    if (disabled[i] || code == ActuatorErrorCode::None) continue;
    if (!list.empty()) list += ", ";
    list += std::to_string(i) + " " + to_string(code);
  }
  return list;
}

}  // namespace aidin_hand2
