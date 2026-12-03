// Purpose: every value of the pure enum helpers, compared against the expected text or mode
//   to_string of ActuatorErrorCode, ActuatorIssue, Alert, HandLifecycle, HomingState, HandModel,
//   ConnectionMode, SafetyPolicy, CommandMode, SetpointMode and CommandSource, parse_hand_model,
//   and to_command_mode(ControllerCommand) inside the SDK
// Method: plain value checks of constexpr noexcept functions, one line per enum value

#include <cstdio>
#include <cstring>

#include <aidin_hand2/types/command.hpp>
#include <aidin_hand2/types/config.hpp>
#include <aidin_hand2/types/diagnostics.hpp>
#include <aidin_hand2/types/state.hpp>

#include "types/hand_command.hpp"

namespace
{

int g_failures = 0;

void check(bool ok, const char* what)
{
  if (!ok) {
    std::printf("FAIL: %s\n", what);
    ++g_failures;
  }
}

// String equality, nullptr safe
bool str_eq(const char* a, const char* b)
{
  return a != nullptr && b != nullptr && std::strcmp(a, b) == 0;
}

using aidin_hand2::to_string;

void test_homing_state()
{
  using aidin_hand2::HomingState;
  std::printf("[to_string] HomingState\n");
  check(str_eq(to_string(HomingState::NotRun), "NotRun"), "HomingState::NotRun");
  check(str_eq(to_string(HomingState::Succeeded), "Succeeded"), "HomingState::Succeeded");
  check(str_eq(to_string(HomingState::InProgress), "InProgress"), "HomingState::InProgress");
  check(str_eq(to_string(HomingState::Failed), "Failed"), "HomingState::Failed");
  check(static_cast<int>(HomingState::Succeeded) == 1, "HomingState::Succeeded == 1");
}

void test_actuator_error_code()
{
  using aidin_hand2::ActuatorErrorCode;
  check(str_eq(to_string(ActuatorErrorCode::None), "None"), "ActuatorErrorCode::None is \"None\"");
  check(str_eq(to_string(ActuatorErrorCode::OverCurrentError), "OverCurrentError"),
        "ActuatorErrorCode::OverCurrentError");
  check(str_eq(to_string(ActuatorErrorCode::OverVoltageError), "OverVoltageError"),
        "ActuatorErrorCode::OverVoltageError");
  check(str_eq(to_string(ActuatorErrorCode::UnderVoltageError), "UnderVoltageError"),
        "ActuatorErrorCode::UnderVoltageError");
  check(str_eq(to_string(ActuatorErrorCode::OverTemperatureError), "OverTemperatureError"),
        "ActuatorErrorCode::OverTemperatureError");
  check(str_eq(to_string(ActuatorErrorCode::CurrentDetectionError), "CurrentDetectionError"),
        "ActuatorErrorCode::CurrentDetectionError");
  check(str_eq(to_string(ActuatorErrorCode::SpeedError), "SpeedError"),
        "ActuatorErrorCode::SpeedError");
  check(str_eq(to_string(ActuatorErrorCode::CommunicationError), "CommunicationError"),
        "ActuatorErrorCode::CommunicationError");
  check(str_eq(to_string(ActuatorErrorCode::FollowingError), "FollowingError"),
        "ActuatorErrorCode::FollowingError");
  check(str_eq(to_string(ActuatorErrorCode::HallSensorError), "HallSensorError"),
        "ActuatorErrorCode::HallSensorError");
  check(str_eq(to_string(ActuatorErrorCode::OverLoadError), "OverLoadError"),
        "ActuatorErrorCode::OverLoadError");
  check(str_eq(to_string(ActuatorErrorCode::PositiveLimitSwitchError), "PositiveLimitSwitchError"),
        "ActuatorErrorCode::PositiveLimitSwitchError");
  check(str_eq(to_string(ActuatorErrorCode::NegativeLimitSwitchError), "NegativeLimitSwitchError"),
        "ActuatorErrorCode::NegativeLimitSwitchError");
  check(str_eq(to_string(ActuatorErrorCode::EmergencySwitchError), "EmergencySwitchError"),
        "ActuatorErrorCode::EmergencySwitchError");
  check(str_eq(to_string(ActuatorErrorCode::Sto1Error), "Sto1Error"),
        "ActuatorErrorCode::Sto1Error");
  check(str_eq(to_string(ActuatorErrorCode::Sto2Error), "Sto2Error"),
        "ActuatorErrorCode::Sto2Error");
  check(str_eq(to_string(ActuatorErrorCode::SerialEncoderChannelAError),
               "SerialEncoderChannelAError"),
        "ActuatorErrorCode::SerialEncoderChannelAError");
  check(str_eq(to_string(ActuatorErrorCode::SerialEncoderChannelADisconnectedError),
               "SerialEncoderChannelADisconnectedError"),
        "ActuatorErrorCode::SerialEncoderChannelADisconnectedError");
  check(str_eq(to_string(ActuatorErrorCode::SerialEncoderChannelBError),
               "SerialEncoderChannelBError"),
        "ActuatorErrorCode::SerialEncoderChannelBError");
  check(str_eq(to_string(ActuatorErrorCode::SerialEncoderChannelBDisconnectedError),
               "SerialEncoderChannelBDisconnectedError"),
        "ActuatorErrorCode::SerialEncoderChannelBDisconnectedError");
}

void test_actuator_issue()
{
  using aidin_hand2::ActuatorIssue;
  check(str_eq(to_string(ActuatorIssue::None), "None"), "ActuatorIssue::None");
  check(str_eq(to_string(ActuatorIssue::NoResponse), "NoResponse"), "ActuatorIssue::NoResponse");
  check(str_eq(to_string(ActuatorIssue::EnableTimeout), "EnableTimeout"), "ActuatorIssue::EnableTimeout");
  check(str_eq(to_string(ActuatorIssue::ErrorLimitReached), "ErrorLimitReached"),
        "ActuatorIssue::ErrorLimitReached");
  check(str_eq(to_string(ActuatorIssue::StopUnconfirmed), "StopUnconfirmed"), "ActuatorIssue::StopUnconfirmed");
  check(str_eq(to_string(ActuatorIssue::HomingEnableTimeout), "HomingEnableTimeout"),
        "ActuatorIssue::HomingEnableTimeout");
  check(str_eq(to_string(ActuatorIssue::HomingDisableTimeout), "HomingDisableTimeout"),
        "ActuatorIssue::HomingDisableTimeout");
  check(str_eq(to_string(ActuatorIssue::HomingReEnableTimeout), "HomingReEnableTimeout"),
        "ActuatorIssue::HomingReEnableTimeout");
  check(str_eq(to_string(ActuatorIssue::HomingSetHomeError), "HomingSetHomeError"),
        "ActuatorIssue::HomingSetHomeError");
  check(str_eq(to_string(ActuatorIssue::HomingSetHomeTimeout), "HomingSetHomeTimeout"),
        "ActuatorIssue::HomingSetHomeTimeout");
  check(str_eq(to_string(ActuatorIssue::ErrorClearFailed), "ErrorClearFailed"), "ActuatorIssue::ErrorClearFailed");
}

void test_alert()
{
  using aidin_hand2::Alert;
  check(str_eq(to_string(Alert::None), "None"), "Alert::None");
  check(str_eq(to_string(Alert::Warn), "Warn"), "Alert::Warn");
  check(str_eq(to_string(Alert::Error), "Error"), "Alert::Error");
  check(static_cast<int>(Alert::Error) == 2, "Alert::Error == 2");
}

void test_hand_lifecycle()
{
  using aidin_hand2::HandLifecycle;
  check(str_eq(to_string(HandLifecycle::Disconnected), "Disconnected"),
        "HandLifecycle::Disconnected");
  check(str_eq(to_string(HandLifecycle::Connected), "Connected"),
        "HandLifecycle::Connected");
  check(str_eq(to_string(HandLifecycle::Running), "Running"),
        "HandLifecycle::Running");
  check(str_eq(to_string(HandLifecycle::Faulted), "Faulted"),
        "HandLifecycle::Faulted");
  check(static_cast<int>(HandLifecycle::Faulted) == 3, "HandLifecycle::Faulted == 3");
}

// A value outside the enum reads "Unknown"
void test_unknown_values()
{
  using namespace aidin_hand2;
  check(str_eq(to_string(static_cast<HandLifecycle>(9)), "Unknown"), "unknown HandLifecycle");
  check(str_eq(to_string(static_cast<HomingState>(9)), "Unknown"), "unknown HomingState");
  check(str_eq(to_string(static_cast<ActuatorErrorCode>(0x1234)), "Unknown"), "unknown ActuatorErrorCode");
  check(str_eq(to_string(static_cast<ActuatorIssue>(99)), "Unknown"), "unknown ActuatorIssue");
  check(str_eq(to_string(static_cast<Alert>(9)), "Unknown"), "unknown Alert");
  check(str_eq(to_string(static_cast<SetpointMode>(9)), "Unknown"), "unknown SetpointMode");
  check(str_eq(to_string(static_cast<CommandSource>(9)), "Unknown"), "unknown CommandSource");
}

void test_hand_model()
{
  using aidin_hand2::HandModel;
  using aidin_hand2::parse_hand_model;
  // constexpr like the other to_string, usable at compile time
  static_assert(parse_hand_model("GEN2B") == HandModel::Gen2B);
  static_assert(to_string(HandModel::Gen2)[0] == 'g');
  check(str_eq(to_string(HandModel::Gen2), "gen2"), "HandModel::Gen2 is \"gen2\"");
  check(str_eq(to_string(HandModel::Gen2B), "gen2b"), "HandModel::Gen2B is \"gen2b\"");
  for (const char* text : {"gen2", "GEN2", "Gen2"}) {
    check(parse_hand_model(text) == HandModel::Gen2, text);
  }
  for (const char* text : {"gen2b", "GEN2B", "Gen2B", "Gen2b"}) {
    check(parse_hand_model(text) == HandModel::Gen2B, text);
  }
  // The only name is the enum in lowercase
  for (const char* text : {"", "gen", "gen2-b", "gen2_b", "gen2c", "gen3", " gen2", "gen2 "}) {
    check(!parse_hand_model(text).has_value(), text);
  }
  check(parse_hand_model(to_string(HandModel::Gen2B)) == HandModel::Gen2B, "to_string round trip");
}

// Lowercase names, the input values of launch arguments and settings
void test_config_enums()
{
  using aidin_hand2::ConnectionMode;
  using aidin_hand2::SafetyPolicy;
  check(str_eq(to_string(ConnectionMode::HandAndTactile), "hand_and_tactile"), "ConnectionMode::HandAndTactile");
  check(str_eq(to_string(ConnectionMode::HandOnly), "hand_only"), "ConnectionMode::HandOnly");
  check(str_eq(to_string(ConnectionMode::TactileOnly), "tactile_only"), "ConnectionMode::TactileOnly");
  check(str_eq(to_string(SafetyPolicy::LooseSafe), "loose_safe"), "SafetyPolicy::LooseSafe");
  check(str_eq(to_string(SafetyPolicy::Safe), "safe"), "SafetyPolicy::Safe");
  check(str_eq(to_string(SafetyPolicy::StrictSafe), "strict_safe"), "SafetyPolicy::StrictSafe");
}

// The three enums of CommandedState, the same values as the ROS 2 CommandState.msg constants
void test_command_echo_enums()
{
  using aidin_hand2::CommandMode;
  using aidin_hand2::CommandSource;
  using aidin_hand2::SetpointMode;
  check(str_eq(to_string(CommandMode::Idle), "Idle"), "CommandMode::Idle");
  check(str_eq(to_string(CommandMode::JointPosition), "JointPosition"), "CommandMode::JointPosition");
  check(str_eq(to_string(CommandMode::JointImpedance), "JointImpedance"), "CommandMode::JointImpedance");
  check(str_eq(to_string(CommandMode::ActuatorPosition), "ActuatorPosition"),
        "CommandMode::ActuatorPosition");
  check(str_eq(to_string(CommandMode::ActuatorEffort), "ActuatorEffort"), "CommandMode::ActuatorEffort");
  check(static_cast<int>(CommandMode::JointPosition) == 1 &&
            static_cast<int>(CommandMode::ActuatorPosition) == 3,
        "CommandMode values");

  check(str_eq(to_string(SetpointMode::None), "None"), "SetpointMode::None");
  check(str_eq(to_string(SetpointMode::ActuatorPosition), "ActuatorPosition"), "SetpointMode::ActuatorPosition");
  check(str_eq(to_string(SetpointMode::ActuatorEffort), "ActuatorEffort"), "SetpointMode::ActuatorEffort");
  check(static_cast<int>(SetpointMode::ActuatorPosition) == 1, "SetpointMode values");

  check(str_eq(to_string(CommandSource::None), "None"), "CommandSource::None");
  check(str_eq(to_string(CommandSource::Command), "Command"), "CommandSource::Command");
  check(str_eq(to_string(CommandSource::Internal), "Internal"), "CommandSource::Internal");
  check(static_cast<int>(CommandSource::Command) == 1, "CommandSource values");
}

void test_to_command_mode()
{
  using namespace aidin_hand2;
  // Each alternative of the ControllerCommand variant and its CommandMode
  check(to_command_mode(ControllerCommand{Idle{}}) == CommandMode::Idle,
        "Idle gives CommandMode::Idle");
  check(to_command_mode(ControllerCommand{JointPositionCommand{}}) == CommandMode::JointPosition,
        "JointPositionCommand gives CommandMode::JointPosition");
  check(to_command_mode(ControllerCommand{JointImpedanceCommand{}}) == CommandMode::JointImpedance,
        "JointImpedanceCommand gives CommandMode::JointImpedance");
  check(to_command_mode(ControllerCommand{ActuatorPositionCommand{}}) == CommandMode::ActuatorPosition,
        "ActuatorPositionCommand gives CommandMode::ActuatorPosition");
  check(to_command_mode(ControllerCommand{ActuatorEffortCommand{}}) == CommandMode::ActuatorEffort,
        "ActuatorEffortCommand gives CommandMode::ActuatorEffort");
}

// The names of the largest enum are non-empty and distinct from each other
void test_distinctness()
{
  using aidin_hand2::ActuatorIssue;
  const char* names[] = {
      to_string(ActuatorIssue::None),
      to_string(ActuatorIssue::NoResponse),
      to_string(ActuatorIssue::EnableTimeout),
      to_string(ActuatorIssue::ErrorLimitReached),
      to_string(ActuatorIssue::StopUnconfirmed),
      to_string(ActuatorIssue::HomingEnableTimeout),
      to_string(ActuatorIssue::HomingDisableTimeout),
      to_string(ActuatorIssue::HomingReEnableTimeout),
      to_string(ActuatorIssue::HomingSetHomeError),
      to_string(ActuatorIssue::HomingSetHomeTimeout),
      to_string(ActuatorIssue::ErrorClearFailed),
  };
  constexpr int kN = sizeof(names) / sizeof(names[0]);
  for (int i = 0; i < kN; ++i) {
    check(names[i] != nullptr && names[i][0] != '\0', "ActuatorIssue name is not empty");
    for (int j = i + 1; j < kN; ++j) {
      check(!str_eq(names[i], names[j]), "ActuatorIssue names are distinct");
    }
  }
}

}  // namespace

int main()
{
  test_homing_state();
  test_actuator_error_code();
  test_actuator_issue();
  test_alert();
  test_hand_lifecycle();
  test_unknown_values();
  test_hand_model();
  test_config_enums();
  test_command_echo_enums();
  test_to_command_mode();
  test_distinctness();
  if (g_failures == 0) {
    std::printf("to_string_test: PASS\n");
  }
  return g_failures;
}
