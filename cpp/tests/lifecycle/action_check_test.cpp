// check_action_allowed: the action table, the destroyed, Faulted and homed gates
// The cause phrases and the exact refusal messages

#include <cstdio>
#include <string>

#include "hand_core/comms/canfd/protocol.hpp"   // canfd::DecodeResult
#include "hand_core/lifecycle/action_check.hpp"

namespace
{
using namespace aidin_hand2;

int g_failures = 0;
void check(bool ok, const char* what)
{
  if (!ok) {
    std::printf("FAIL: %s\n", what);
    ++g_failures;
  }
}

bool contains(const std::string& s, const char* sub) { return s.find(sub) != std::string::npos; }

// The cause of every Faulted cell, which the refusal must carry
constexpr std::uint16_t kCause = error_code::kReceiveLost;

// One cell, want_code 0 = allowed
void cell(HandAction a, HandLifecycle lc, bool homed, std::uint16_t want_code, const char* tag)
{
  // Faulted is observed with Running requested, every other state is both
  const HandLifecycle requested = lc == HandLifecycle::Faulted ? HandLifecycle::Running : lc;
  const std::uint16_t fault_code = lc == HandLifecycle::Faulted ? kCause : 0;
  const Status s = check_action_allowed(a, requested, lc, /*destroyed=*/false, fault_code, homed);
  if (s.code != want_code) {
    std::printf("FAIL: %s (got E%u, want E%u)\n", tag, unsigned{s.code}, unsigned{want_code});
    ++g_failures;
  }
}

void test_destroyed_gate()
{
  const HandAction actions[] = {HandAction::Connect,    HandAction::Disconnect, HandAction::ClearFault,
                                HandAction::Run,        HandAction::Stop,       HandAction::Home,
                                HandAction::SetCommand, HandAction::SetTactileBias,
                                HandAction::ResetTactileBias};
  for (HandAction a : actions) {
    // E207 whatever the lifecycle and homing, ahead of the Faulted cause
    const Status s = check_action_allowed(a, HandLifecycle::Running, HandLifecycle::Faulted,
                                          /*destroyed=*/true, kCause, /*homed=*/true);
    check(s.code == error_code::kHandDestroyed, "destroyed refuses every action with E207");
  }
}

void test_transition_table()
{
  using L = HandLifecycle;
  const bool H = true;  // homed, which only SetCommand reads
  const std::uint16_t ok = 0;
  const std::uint16_t already = error_code::kAlreadyConnected;
  const std::uint16_t not_connected = error_code::kNotConnected;
  const std::uint16_t not_running = error_code::kNotRunning;
  const std::uint16_t hand_running = error_code::kHandRunning;

  // Connect, Connected already meets its postcondition and the method no-ops
  cell(HandAction::Connect, L::Disconnected, H, ok, "Connect@Disconnected allowed");
  cell(HandAction::Connect, L::Connected,    H, ok, "Connect@Connected allowed, the method no-ops");
  cell(HandAction::Connect, L::Running,      H, already, "Connect@Running refused");
  cell(HandAction::Connect, L::Faulted,      H, kCause, "Connect@Faulted refused with the cause");

  // Disconnect, allowed everywhere, Disconnected no-ops and Faulted only closes
  cell(HandAction::Disconnect, L::Disconnected, H, ok, "Disconnect@Disconnected allowed, the method no-ops");
  cell(HandAction::Disconnect, L::Connected,    H, ok, "Disconnect@Connected allowed");
  cell(HandAction::Disconnect, L::Running,      H, ok, "Disconnect@Running allowed, the method stops first");
  cell(HandAction::Disconnect, L::Faulted,      H, ok, "Disconnect@Faulted allowed");

  // ClearFault, Faulted reopens first, Connected clears and checks only
  cell(HandAction::ClearFault, L::Disconnected, H, not_connected, "ClearFault@Disconnected refused with E202");
  cell(HandAction::ClearFault, L::Connected,    H, ok, "ClearFault@Connected allowed, clear and check");
  cell(HandAction::ClearFault, L::Running,      H, hand_running, "ClearFault@Running refused with E206");
  cell(HandAction::ClearFault, L::Faulted,      H, ok, "ClearFault@Faulted allowed, back to normal");

  // Run
  cell(HandAction::Run, L::Disconnected, H, not_connected, "Run@Disconnected refused");
  cell(HandAction::Run, L::Connected,    H, ok, "Run@Connected allowed");
  cell(HandAction::Run, L::Running,      H, ok, "Run@Running allowed, the method no-ops");
  cell(HandAction::Run, L::Faulted,      H, kCause, "Run@Faulted refused with the cause");

  // Stop, Connected is already torque free and the method no-ops
  cell(HandAction::Stop, L::Disconnected, H, not_connected, "Stop@Disconnected refused");
  cell(HandAction::Stop, L::Connected,    H, ok, "Stop@Connected allowed, the method no-ops");
  cell(HandAction::Stop, L::Running,      H, ok, "Stop@Running allowed");
  cell(HandAction::Stop, L::Faulted,      H, kCause, "Stop@Faulted refused with the cause");

  // Home
  cell(HandAction::Home, L::Disconnected, H, not_connected, "Home@Disconnected refused");
  cell(HandAction::Home, L::Connected,    H, ok, "Home@Connected allowed");
  cell(HandAction::Home, L::Running,      H, ok, "Home@Running allowed");
  cell(HandAction::Home, L::Faulted,      H, kCause, "Home@Faulted refused with the cause");

  // SetCommand, homed
  cell(HandAction::SetCommand, L::Disconnected, H, not_connected, "SetCommand@Disconnected refused");
  cell(HandAction::SetCommand, L::Connected,    H, not_running, "SetCommand@Connected refused, nothing is sent");
  cell(HandAction::SetCommand, L::Running,      H, ok, "SetCommand@Running allowed");
  cell(HandAction::SetCommand, L::Faulted,      H, kCause, "SetCommand@Faulted refused with the cause");

  // SetTactileBias and ResetTactileBias, allowed while the RT loop runs
  for (HandAction a : {HandAction::SetTactileBias, HandAction::ResetTactileBias}) {
    cell(a, L::Disconnected, H, not_connected, "TactileBias@Disconnected refused");
    cell(a, L::Connected,    H, ok, "TactileBias@Connected allowed, no torque needed");
    cell(a, L::Running,      H, ok, "TactileBias@Running allowed");
    cell(a, L::Faulted,      H, kCause, "TactileBias@Faulted refused with the cause");
  }
}

void test_faulted_rejection_uses_cause()
{
  auto rejection_for = [](std::uint16_t cause) {
    return check_action_allowed(HandAction::Run, HandLifecycle::Running, HandLifecycle::Faulted,
                                false, cause, true);
  };
  for (const std::uint16_t cause :
       {error_code::kReceiveLost, error_code::kTransmitFailed, error_code::kStopUnconfirmed,
        error_code::kStopTimeout, error_code::kErrorLimitReached, error_code::kControlLoopTerminated,
        error_code::kNoFirstFrame, error_code::kInterfaceDown, error_code::kNoResponse,
        error_code::kErrorClearFailed}) {
    check(rejection_for(cause).code == cause, "Faulted refusal carries the cause number");
  }

  // A Faulted with no cause recorded is a broken SDK invariant
  check(rejection_for(0).code == error_code::kInternalError, "Faulted with no cause recorded refuses with E902");
}

void test_setcommand_homed_gate()
{
  using L = HandLifecycle;
  // Refused with E205 before homing, allowed after, outside Faulted
  cell(HandAction::SetCommand, L::Running, /*homed=*/false, error_code::kNotHomed, "SetCommand unhomed refused");
  cell(HandAction::SetCommand, L::Running, /*homed=*/true, 0, "SetCommand homed allowed");
  // Faulted refuses first, homed or not
  cell(HandAction::SetCommand, L::Faulted, /*homed=*/false, kCause, "SetCommand@Faulted refused ahead of homing");
}

void test_cause_phrases()
{
  // fault_phrase, the event of a cause number in the words of its RT log line
  // The detail such as errno or the receive anomaly stays in the log line
  check(fault_phrase(error_code::kReceiveLost) == "communication lost", "phrase: E403");
  check(fault_phrase(error_code::kTransmitFailed) == "CAN TX failed", "phrase: E404");
  check(fault_phrase(error_code::kStopUnconfirmed) == "stop not confirmed", "phrase: E402");
  check(fault_phrase(error_code::kStopTimeout) == "stop timed out", "phrase: E505");
  check(fault_phrase(error_code::kErrorLimitReached) == "actuator error limit reached", "phrase: E507");
  check(fault_phrase(error_code::kControlLoopTerminated) == "control loop terminated", "phrase: E602");
  check(fault_phrase(error_code::kOtherMaster) == "another master commanding this hand", "phrase: E307");
  check(fault_phrase(error_code::kNoFirstFrame) == "fault clear failed", "phrase: clear_fault() reopen failed");
  check(fault_phrase(error_code::kInterfaceDown) == "fault clear failed", "phrase: clear_fault() interface failed");
  check(fault_phrase(error_code::kNoResponse) == "fault clear failed", "phrase: clear_fault() no response");
  check(fault_phrase(error_code::kErrorClearFailed) == "actuator errors not cleared", "phrase: E506");
  check(fault_phrase(0).empty(), "phrase: 0 is empty");

  // transmit_errno_suffix, empty for 0 or less, the errno otherwise
  check(transmit_errno_suffix(0).empty(), "errno suffix: 0 is empty");
  check(contains(transmit_errno_suffix(6), "errno 6"), "errno suffix: 6 is named");

  // receive_anomaly_suffix, only another master's command is named
  using canfd::DecodeResult;
  check(receive_anomaly_suffix(static_cast<int>(DecodeResult::Decoded)).empty(),
        "anomaly: Decoded is empty");
  check(receive_anomaly_suffix(static_cast<int>(DecodeResult::ConflictingCommand)) ==
            ", last RX error: conflicting command",
        "anomaly: ConflictingCommand");
  check(receive_anomaly_suffix(static_cast<int>(DecodeResult::LengthError)).empty(),
        "anomaly: LengthError is empty");
  check(receive_anomaly_suffix(static_cast<int>(DecodeResult::Unknown)).empty(),
        "anomaly: Unknown is empty");
  check(receive_anomaly_suffix(static_cast<int>(DecodeResult::Error)).empty(),
        "anomaly: Error is empty");
}

// Refusal messages carry the cause and no remedy
void test_rejection_messages()
{
  auto status = [](HandAction a, HandLifecycle requested, HandLifecycle observed, bool homed = true) {
    return check_action_allowed(a, requested, observed, /*destroyed=*/false, 0, homed);
  };
  auto expect = [](const Status& got, unsigned code, const char* message, const char* what) {
    if (got.code != code || got.message != message) {
      std::printf("FAIL: %s\n  got  E%u %s\n  want E%u %s\n", what, unsigned{got.code},
                  got.message.c_str(), code, message);
      ++g_failures;
    }
  };
  using L = HandLifecycle;
  expect(status(HandAction::Connect, L::Running, L::Running), 201, "cannot connect hand: already connected",
         "Connect@Running");
  expect(status(HandAction::Run, L::Disconnected, L::Disconnected), 202, "cannot run hand: not connected",
         "Run@Disconnected");
  expect(status(HandAction::ClearFault, L::Disconnected, L::Disconnected), 202,
         "cannot clear fault: not connected", "ClearFault@Disconnected");
  expect(status(HandAction::SetCommand, L::Disconnected, L::Disconnected), 202,
         "cannot set command: not connected", "SetCommand@Disconnected");
  expect(status(HandAction::SetCommand, L::Connected, L::Connected), 204, "cannot set command: not running",
         "SetCommand@Connected");
  expect(status(HandAction::SetCommand, L::Running, L::Running, /*homed=*/false), 205,
         "cannot set command: not homed", "SetCommand unhomed");
  expect(status(HandAction::ClearFault, L::Running, L::Running), 206, "cannot clear fault: running",
         "ClearFault@Running");
  expect(check_action_allowed(HandAction::Connect, L::Connected, L::Connected, /*destroyed=*/true, 0, true),
         207, "cannot use hand: hand is destroyed", "destroyed");
  expect(check_action_allowed(HandAction::Run, L::Running, L::Faulted, false, error_code::kReceiveLost, true),
         403, "cannot run hand: hand faulted (communication lost)", "Run@Faulted E403");
  expect(check_action_allowed(HandAction::Connect, L::Running, L::Faulted, false,
                              error_code::kErrorLimitReached, true),
         507, "cannot connect hand: hand faulted (actuator error limit reached)", "Connect@Faulted E507");
  expect(check_action_allowed(HandAction::Home, L::Connected, L::Faulted, false, error_code::kNoResponse,
                              true),
         501, "cannot home hand: hand faulted (fault clear failed)", "Home@Faulted E501");
  expect(check_action_allowed(HandAction::Run, L::Running, L::Faulted, false, 0, true), 902,
         "cannot run hand: hand faulted", "Run@Faulted, cause not recorded");
}

// The table reads the request, and an observed Faulted rules over it
void test_requested_versus_observed()
{
  auto allowed = [](HandAction a, HandLifecycle requested, HandLifecycle observed) {
    const std::uint16_t fault_code = observed == HandLifecycle::Faulted ? kCause : 0;
    return check_action_allowed(a, requested, observed, /*destroyed=*/false, fault_code, /*homed=*/true).ok();
  };

  // Stop requested, not yet confirmed: the request rules
  check(!allowed(HandAction::SetCommand, HandLifecycle::Connected, HandLifecycle::Running),
        "requested Connected, observed Running: SetCommand refused");
  check(allowed(HandAction::Stop, HandLifecycle::Connected, HandLifecycle::Running),
        "requested Connected, observed Running: stop() again allowed");

  // Run requested, not yet confirmed: a command is still refused
  check(!allowed(HandAction::SetCommand, HandLifecycle::Running, HandLifecycle::Connected),
        "requested Running, observed Connected: SetCommand refused");
  check(allowed(HandAction::SetCommand, HandLifecycle::Running, HandLifecycle::Running),
        "requested and observed Running: SetCommand allowed");

  // An observed Faulted rules, only the actions that list Faulted pass
  check(allowed(HandAction::ClearFault, HandLifecycle::Running, HandLifecycle::Faulted),
        "observed Faulted: clear_fault() allowed");
  check(allowed(HandAction::Disconnect, HandLifecycle::Running, HandLifecycle::Faulted),
        "observed Faulted: disconnect() allowed");
  check(!allowed(HandAction::Run, HandLifecycle::Running, HandLifecycle::Faulted),
        "observed Faulted: run() refused");
}

// A reported model other than HandConfig::hand_model is refused, no report passes
void test_hand_model_check()
{
  check(check_hand_model("connect hand", HandModel::Gen2, std::nullopt).ok(), "no reported model passes");
  check(check_hand_model("connect hand", HandModel::Gen2, HandModel::Gen2).ok(), "the same model passes");

  const Status refused = check_hand_model("connect hand", HandModel::Gen2, HandModel::Gen2B);
  check(refused.code == error_code::kHandModelMismatch, "another model is refused with E111");
  check(refused.message == "cannot connect hand: hand_model is gen2, the hand reports gen2b",
        "the refusal names both models");
}

// Frame names in messages and in the Diagnostics block carry the CAN id of the hand's side
void test_frame_ids_in_text()
{
  const auto mask = static_cast<std::uint16_t>((1U << static_cast<unsigned>(canfd::StateFrame::Position)) |
                                               (1U << static_cast<unsigned>(canfd::StateFrame::Palm2)));
  check(frame_list(mask, HandSide::Left) == "position (0x221), palm2 (0x238)", "frame list on the left");
  check(frame_list(mask, HandSide::Right) == "position (0x121), palm2 (0x138)", "frame list on the right");

  const auto status = static_cast<std::uint16_t>(1U << static_cast<unsigned>(canfd::StateFrame::StatusWord));
  check(frame_list(status, HandSide::Right) == "status (0x124)", "the status frame is named status");

  DiagnosticsSnapshot diagnostics{};
  diagnostics.comms_health.receive_status.fill(CommsStatus::Ok);
  diagnostics.comms_health.receive_interval_ms.fill(2.0F);
  diagnostics.comms_health.transmit_status[0] = CommsStatus::Failed;
  const std::string text = diagnostics_text(diagnostics, {}, {}, HandSide::Right);
  check(text.find("frame       id     status    ms        frame       id     status    ms\n") != std::string::npos,
        "frame table heading");
  check(text.find("position    0x121  Ok        2.0       thumb       0x131  Ok        2.0\n") != std::string::npos,
        "frame table row with ids");
  check(text.find("status      0x124  Ok        2.0       ring        0x134  Ok        2.0\n") != std::string::npos,
        "frame table names the status frame");
  check(text.find("command     -      Failed    -         palm1_upper 0x136  Ok        2.0\n") != std::string::npos,
        "frame table shows a failed transmit without an interval");
}

}  // namespace

int main()
{
  test_destroyed_gate();
  test_transition_table();
  test_faulted_rejection_uses_cause();
  test_setcommand_homed_gate();
  test_cause_phrases();
  test_requested_versus_observed();
  test_rejection_messages();
  test_hand_model_check();
  test_frame_ids_in_text();
  if (g_failures == 0) {
    std::printf("action_check_test: PASS\n");
  }
  return g_failures;
}
