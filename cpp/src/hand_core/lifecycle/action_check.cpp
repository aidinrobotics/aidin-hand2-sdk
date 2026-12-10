#include "hand_core/lifecycle/action_check.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <system_error>

#include "hand_core/comms/canfd/protocol.hpp"

namespace aidin_hand2
{

namespace
{

// ------------------------------- Action table -------------------------------

// The lifecycle value's bit in allowed_states
constexpr unsigned bit(HandLifecycle state) { return 1U << static_cast<unsigned>(state); }

// kActionTable and kActionPhrase are fixed to this size
constexpr std::size_t kActionCount = static_cast<std::size_t>(HandAction::ResetTactileBias) + 1;

// A rejection's number and the text appended to "cannot <action>: ", null in kNever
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

// Rejection reasons for the table's two reason columns
constexpr Reason kNever            {0, nullptr};
constexpr Reason kAlreadyConnected {error_code::kAlreadyConnected, "already connected"};
constexpr Reason kNotConnected     {error_code::kNotConnected, "not connected"};
constexpr Reason kNotRunning       {error_code::kNotRunning, "not running"};
constexpr Reason kHandRunning      {error_code::kHandRunning, "running"};

// Outside the table, the gate after it
constexpr Reason kNotHomed         {error_code::kNotHomed, "not homed"};

// Row order is HandAction order
// Connect, Disconnect, Run and Stop are no-ops in the state they end in
constexpr ActionRule kActionTable[kActionCount] = {
    // allowed_states               disconnected_reason  other_reason
    {kDisc | kConn,                 kNever,              kAlreadyConnected},  // Connect
    {kDisc | kConn | kRun | kFault, kNever,              kNever},             // Disconnect
    {kConn | kFault,                kNotConnected,       kHandRunning},       // ClearFault
    {kConn | kRun,                  kNotConnected,       kNever},             // Run
    {kConn | kRun,                  kNotConnected,       kNever},             // Stop
    {kConn | kRun,                  kNotConnected,       kNever},             // Home
    {kRun,                          kNotConnected,       kNotRunning},        // SetCommand
    {kConn | kRun,                  kNotConnected,       kNever},             // SetTactileBias
    {kConn | kRun,                  kNotConnected,       kNever},             // ResetTactileBias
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
std::string cannot(HandAction action, const std::string& reason)
{
  return std::string("cannot ") + kActionPhrase[static_cast<std::size_t>(action)] + ": " + reason;
}

// The words of a code the table or the homed gate refuses with, null for a fault's cause
const char* table_reason(std::uint16_t code)
{
  for (const Reason& reason : {kAlreadyConnected, kNotConnected, kNotRunning, kHandRunning, kNotHomed}) {
    if (reason.code == code) return reason.text;
  }
  return nullptr;
}

// ------------------------------- Block layout -------------------------------

// Characters: a block's rules, its key column, and the table columns after it
constexpr std::size_t kBlockWidth        = 68;
constexpr std::size_t kBlockKeyWidth     = 12;
constexpr std::size_t kNarrowColumnWidth = 10;
constexpr std::size_t kIssueColumnWidth  = 24;
constexpr std::size_t kIdColumnWidth     = 7;

// A row of items wraps before this column, its next line starting at the value column
constexpr std::size_t kWrapWidth = 80;

// Pads text with spaces to width, or adds one space when it is already as wide
std::string padded(std::string text, std::size_t width)
{
  text.resize(std::max(width, text.size() + 1), ' ');
  return text;
}

// A block row of items joined by ", ", wrapped at kWrapWidth
std::string wrapped_row(std::string key, const std::vector<std::string>& items)
{
  std::string text;
  std::string line = padded(std::move(key), kBlockKeyWidth);
  bool line_has_item = false;
  for (std::size_t i = 0; i < items.size(); ++i) {
    const std::string item = items[i] + (i + 1 < items.size() ? "," : "");
    if (line_has_item && line.size() + 1 + item.size() > kWrapWidth) {
      text += line + "\n";
      line = std::string(kBlockKeyWidth, ' ');
      line_has_item = false;
    }
    line += (line_has_item ? " " : "") + item;
    line_has_item = true;
  }
  return text + line + "\n";
}

// "0x<id>", the CAN id of the frame on that side
std::string frame_id_text(HandSide side, canfd::StateFrame frame)
{
  char text[8];
  std::snprintf(text, sizeof(text), "0x%03X", static_cast<unsigned>(canfd::state_id(side, frame)));
  return text;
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
  const std::uint16_t code = action_refusal(action, requested, observed, destroyed, fault_code, homed);
  if (code == 0) return {};
  return {code, action_refusal_message(action, code)};
}

std::uint16_t action_refusal(HandAction action, HandLifecycle requested, HandLifecycle observed,
                             bool destroyed, std::uint16_t fault_code, bool homed) noexcept
{
  if (destroyed) return error_code::kHandDestroyed;

  const ActionRule& rule = kActionTable[static_cast<std::size_t>(action)];

  // Only an action whose row allows Faulted passes an observed Faulted
  // A Faulted with no cause recorded is an SDK bug
  if (observed == HandLifecycle::Faulted) {
    if ((rule.allowed_states & bit(HandLifecycle::Faulted)) != 0U) return 0;
    return fault_code == 0 ? error_code::kInternalError : fault_code;
  }

  if ((rule.allowed_states & bit(requested)) == 0U) {
    return (requested == HandLifecycle::Disconnected ? rule.disconnected_reason : rule.other_reason).code;
  }

  // A command needs an observed Running, not only a requested one
  if (action == HandAction::SetCommand && observed != HandLifecycle::Running) return rule.other_reason.code;

  if (action == HandAction::SetCommand && !homed) return error_code::kNotHomed;
  return 0;
}

std::string action_refusal_message(HandAction action, std::uint16_t code)
{
  if (code == error_code::kHandDestroyed) return hand_destroyed().message;
  if (const char* reason = table_reason(code)) return cannot(action, reason);

  // Any other code is the cause of a Faulted hand, E902 the one with no cause recorded
  const std::string cause = code == error_code::kInternalError ? std::string() : fault_phrase(code);
  return cannot(action, cause.empty() ? "hand faulted" : "hand faulted (" + cause + ")");
}

Status check_hand_model(const char* operation, HandModel configured, const std::optional<HandModel>& reported)
{
  if (!reported || *reported == configured) {
    return {};
  }
  return {error_code::kHandModelMismatch, std::string("cannot ") + operation + ": hand_model is " +
                                              to_string(configured) + ", the hand reports " + to_string(*reported)};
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

std::string frame_list(std::uint16_t mask, HandSide side)
{
  std::string list;
  for (std::size_t frame_index = 0; frame_index < canfd::kStateFrameCount; ++frame_index) {
    if (!(mask & (1U << frame_index))) continue;
    if (!list.empty()) list += ", ";
    const auto frame = static_cast<canfd::StateFrame>(frame_index);
    list += std::string(canfd::to_string(frame)) + " (" + frame_id_text(side, frame) + ")";
  }
  return list;
}

std::string fault_phrase(std::uint16_t fault_code)
{
  switch (fault_code) {
    case 0:                                  return "";
    case error_code::kStopUnconfirmed:       return "stop not confirmed";
    case error_code::kReceiveLost:           return "communication lost";
    case error_code::kTransmitFailed:        return "CAN TX failed";
    case error_code::kStopTimeout:           return "stop timed out";
    case error_code::kErrorLimitReached:     return "actuator error limit reached";
    case error_code::kErrorClearFailed:      return "actuator errors not cleared";
    case error_code::kControlLoopTerminated: return "control loop terminated";
    case error_code::kOtherMaster:           return "another master commanding this hand";
    default:                                 break;
  }
  // The rest are the steps of a clear_fault() that failed and left the hand Faulted
  return "fault clear failed";
}

std::string stop_failure_reason(std::uint16_t fault_code)
{
  if (fault_code == error_code::kStopTimeout) {
    return "actuators did not stop within 1000 ms";
  }
  if (fault_code == error_code::kStopUnconfirmed) {
    return "stop not confirmed (CAN communication failed)";
  }
  return "hand faulted (" + fault_phrase(fault_code) + ")";
}

std::string actuator_list(const std::array<bool, kActuatorCount>& marked)
{
  std::string list;
  for (std::size_t actuator_index = 0; actuator_index < kActuatorCount; ++actuator_index) {
    if (!marked[actuator_index]) continue;
    if (!list.empty()) list += ",";
    list += std::to_string(actuator_index);
  }
  return list.empty() ? "none" : list;
}

std::string actuator_error_list(const DiagnosticsSnapshot& diagnostics,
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

std::string actuator_error_text(ActuatorErrorCode code)
{
  if (code == ActuatorErrorCode::None) return "None";
  char hex_text[8];
  std::snprintf(hex_text, sizeof(hex_text), "0x%04X", static_cast<unsigned>(code));
  return std::string(to_string(code)) + " (" + hex_text + ")";
}

// -------------------------------- Log blocks --------------------------------

std::string block_title(const char* title)
{
  const std::string text = std::string(" ") + title + " ";
  const std::size_t dashes = kBlockWidth - text.size();
  return std::string(dashes - dashes / 2, '-') + text + std::string(dashes / 2, '-') + "\n";
}

std::string block_end()
{
  return std::string(kBlockWidth, '-');
}

std::string block_row(std::string key, const std::string& value)
{
  return padded(std::move(key), kBlockKeyWidth) + value + "\n";
}

std::string diagnostics_text(const DiagnosticsSnapshot& diagnostics, const std::array<bool, kActuatorCount>& disabled,
                             const std::vector<std::string>& counted, HandSide side)
{
  const auto number = [](double value, const char* format) {
    char text[32];
    std::snprintf(text, sizeof(text), format, value);
    return std::string(text);
  };
  const auto trimmed = [](std::string line) {
    while (!line.empty() && line.back() == ' ') line.pop_back();
    return line + "\n";
  };

  const LoopHealth& loop = diagnostics.loop_health;
  std::string text = block_title("Diagnostics");
  text += block_row("alert", to_string(diagnostics.alert));
  text += block_row("lifecycle", to_string(diagnostics.lifecycle));
  text += block_row("homing", to_string(diagnostics.homing_state));
  text += block_row("rejected", std::to_string(diagnostics.rejected_command_count));
  if (!counted.empty()) text += wrapped_row("counted", counted);
  text += block_row("loop", std::to_string(loop.cycles) + " cycles, " + std::to_string(loop.deadline_misses) +
                                " deadline misses, period " + number(loop.period_ms, "%.2f") + " ms, compute " +
                                number(loop.compute_ms, "%.2f") + " ms");

  text += "\n" + padded("actuator", kBlockKeyWidth) + padded("enabled", kNarrowColumnWidth) +
          padded("issue", kIssueColumnWidth) + "error\n";
  for (std::size_t i = 0; i < kActuatorCount; ++i) {
    std::string row = padded(std::to_string(i), kBlockKeyWidth);
    if (disabled[i]) {
      text += row + "disabled\n";
      continue;
    }
    const ActuatorHealth& actuator = diagnostics.actuator_health[i];
    row += padded(actuator.enabled ? "yes" : "no", kNarrowColumnWidth) +
           padded(to_string(actuator.issue), kIssueColumnWidth) + actuator_error_text(actuator.actuator_error_code);
    text += row + "\n";
  }

  // ms is "-" while the interval is NaN, which is whenever the status is not Ok
  const auto cell = [&](const std::string& name, const std::string& id, CommsStatus status, float value) {
    const std::string ms = std::isnan(value) ? "-" : number(value, "%.1f");
    return padded(name, kBlockKeyWidth) + padded(id, kIdColumnWidth) + padded(to_string(status), kNarrowColumnWidth) +
           padded(ms, kNarrowColumnWidth);
  };

  // canfd::StateFrame order
  const CommsHealthSnapshot& comms = diagnostics.comms_health;
  const auto receive_cell = [&](std::size_t frame_index) {
    const auto frame = static_cast<canfd::StateFrame>(frame_index);
    return cell(canfd::to_string(frame), frame_id_text(side, frame), comms.receive_status[frame_index],
                comms.receive_interval_ms[frame_index]);
  };

  // The hand frames and, after a blank row, the command on the left, the tactile frames on the right
  const std::size_t first_tactile = static_cast<std::size_t>(canfd::StateFrame::Thumb);
  const std::size_t command_row = first_tactile + 1;
  const std::string heading = padded("frame", kBlockKeyWidth) + padded("id", kIdColumnWidth) +
                              padded("status", kNarrowColumnWidth) + padded("ms", kNarrowColumnWidth);
  const std::string blank(kBlockKeyWidth + kIdColumnWidth + 2 * kNarrowColumnWidth, ' ');
  text += "\n" + trimmed(heading + heading);
  for (std::size_t row = 0; first_tactile + row < canfd::kStateFrameCount; ++row) {
    std::string left = blank;
    if (row < first_tactile) left = receive_cell(row);
    if (row == command_row) left = cell("command", "-", comms.transmit_status[0], comms.transmit_interval_ms[0]);
    text += trimmed(left + receive_cell(first_tactile + row));
  }
  return text + block_end();
}

}  // namespace aidin_hand2
