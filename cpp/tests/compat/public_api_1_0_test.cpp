// The 1.0 public API compiles and links against the current headers
// Frozen at 1.0.0, a 1.x minor adds its own file such as public_api_1_1_test.cpp

#include <chrono>
#include <cstdint>
#include <functional>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

#include <aidin_hand2/aidin_hand2.hpp>

namespace
{
using namespace aidin_hand2;

template <class Enum>
constexpr long long value_of(Enum value)
{
  return static_cast<long long>(value);
}

constexpr bool same(const char* text, std::string_view expected)
{
  return std::string_view(text) == expected;
}

template <class T>
void use(const T&)
{
}

// -------------------------------- Enum values -------------------------------

static_assert(value_of(HandLifecycle::Disconnected) == 0);
static_assert(value_of(HandLifecycle::Connected) == 1);
static_assert(value_of(HandLifecycle::Running) == 2);
static_assert(value_of(HandLifecycle::Faulted) == 3);

static_assert(value_of(HomingState::NotRun) == 0);
static_assert(value_of(HomingState::Succeeded) == 1);
static_assert(value_of(HomingState::InProgress) == 2);
static_assert(value_of(HomingState::Failed) == 3);

static_assert(value_of(HandSide::Left) == 0);
static_assert(value_of(HandSide::Right) == 1);

static_assert(value_of(Finger::Thumb) == 0);
static_assert(value_of(Finger::Index) == 1);
static_assert(value_of(Finger::Middle) == 2);
static_assert(value_of(Finger::Ring) == 3);
static_assert(value_of(Finger::Baby) == 4);

static_assert(value_of(TactileArea::Thumb) == 0);
static_assert(value_of(TactileArea::Index) == 1);
static_assert(value_of(TactileArea::Middle) == 2);
static_assert(value_of(TactileArea::Ring) == 3);
static_assert(value_of(TactileArea::Baby) == 4);
static_assert(value_of(TactileArea::Palm) == 5);

static_assert(value_of(HandModel::Gen2) == 0);
static_assert(value_of(HandModel::Gen2B) == 1);

static_assert(value_of(ConnectionMode::TactileIncluded) == 0);
static_assert(value_of(ConnectionMode::TactileExcluded) == 1);
static_assert(value_of(ConnectionMode::TactileOnly) == 2);

static_assert(value_of(SafetyPolicy::LooseSafe) == 0);
static_assert(value_of(SafetyPolicy::Safe) == 1);
static_assert(value_of(SafetyPolicy::StrictSafe) == 2);

static_assert(value_of(WorkspaceClamp::PreserveFlexion) == 0);
static_assert(value_of(WorkspaceClamp::Nearest) == 1);

static_assert(value_of(CommandMode::Idle) == 0);
static_assert(value_of(CommandMode::JointPosition) == 1);
static_assert(value_of(CommandMode::JointImpedance) == 2);
static_assert(value_of(CommandMode::ActuatorPosition) == 3);
static_assert(value_of(CommandMode::ActuatorEffort) == 4);

static_assert(value_of(SetpointMode::None) == 0);
static_assert(value_of(SetpointMode::ActuatorPosition) == 1);
static_assert(value_of(SetpointMode::ActuatorEffort) == 2);

static_assert(value_of(CommandSource::None) == 0);
static_assert(value_of(CommandSource::Command) == 1);
static_assert(value_of(CommandSource::Internal) == 2);

static_assert(std::is_same_v<std::underlying_type_t<Alert>, std::uint8_t>);
static_assert(value_of(Alert::None) == 0);
static_assert(value_of(Alert::Warn) == 1);
static_assert(value_of(Alert::Error) == 2);

static_assert(std::is_same_v<std::underlying_type_t<ActuatorIssue>, std::uint8_t>);
static_assert(value_of(ActuatorIssue::None) == 0);
static_assert(value_of(ActuatorIssue::NoResponse) == 1);
static_assert(value_of(ActuatorIssue::EnableTimeout) == 2);
static_assert(value_of(ActuatorIssue::ErrorLimitReached) == 3);
static_assert(value_of(ActuatorIssue::StopUnconfirmed) == 4);
static_assert(value_of(ActuatorIssue::HomingEnableTimeout) == 5);
static_assert(value_of(ActuatorIssue::HomingDisableTimeout) == 6);
static_assert(value_of(ActuatorIssue::HomingReEnableTimeout) == 7);
static_assert(value_of(ActuatorIssue::HomingSetHomeError) == 8);
static_assert(value_of(ActuatorIssue::HomingSetHomeTimeout) == 9);
static_assert(value_of(ActuatorIssue::ErrorClearFailed) == 10);

static_assert(std::is_same_v<std::underlying_type_t<ActuatorErrorCode>, std::uint16_t>);
static_assert(value_of(ActuatorErrorCode::None) == 0x0000);
static_assert(value_of(ActuatorErrorCode::OverCurrentError) == 0x2310);
static_assert(value_of(ActuatorErrorCode::OverVoltageError) == 0x3210);
static_assert(value_of(ActuatorErrorCode::UnderVoltageError) == 0x3220);
static_assert(value_of(ActuatorErrorCode::OverTemperatureError) == 0x4210);
static_assert(value_of(ActuatorErrorCode::CurrentDetectionError) == 0x5210);
static_assert(value_of(ActuatorErrorCode::SpeedError) == 0x7310);
static_assert(value_of(ActuatorErrorCode::CommunicationError) == 0x7500);
static_assert(value_of(ActuatorErrorCode::FollowingError) == 0x8611);
static_assert(value_of(ActuatorErrorCode::HallSensorError) == 0xFF01);
static_assert(value_of(ActuatorErrorCode::OverLoadError) == 0xFF02);
static_assert(value_of(ActuatorErrorCode::PositiveLimitSwitchError) == 0xFF03);
static_assert(value_of(ActuatorErrorCode::NegativeLimitSwitchError) == 0xFF04);
static_assert(value_of(ActuatorErrorCode::EmergencySwitchError) == 0xFF05);
static_assert(value_of(ActuatorErrorCode::Sto1Error) == 0xFF06);
static_assert(value_of(ActuatorErrorCode::Sto2Error) == 0xFF07);
static_assert(value_of(ActuatorErrorCode::SerialEncoderChannelAError) == 0xFF24);
static_assert(value_of(ActuatorErrorCode::SerialEncoderChannelADisconnectedError) == 0xFF25);
static_assert(value_of(ActuatorErrorCode::SerialEncoderChannelBError) == 0xFF26);
static_assert(value_of(ActuatorErrorCode::SerialEncoderChannelBDisconnectedError) == 0xFF27);

static_assert(value_of(LogLevel::Trace) == 0);
static_assert(value_of(LogLevel::Debug) == 1);
static_assert(value_of(LogLevel::Info) == 2);
static_assert(value_of(LogLevel::Warn) == 3);
static_assert(value_of(LogLevel::Error) == 4);
static_assert(value_of(LogLevel::Critical) == 5);
static_assert(value_of(LogLevel::Off) == 6);

// -------------------------------- Error codes -------------------------------

static_assert(error_code::kInterfaceNameEmpty == 101);
static_assert(error_code::kHandSideInvalid == 102);
static_assert(error_code::kHandModelInvalid == 103);
static_assert(error_code::kTactileOnly == 104);
static_assert(error_code::kMaxEffortInvalid == 105);
static_assert(error_code::kJointPositionConfigInvalid == 106);
static_assert(error_code::kImpedanceStiffnessInvalid == 107);
static_assert(error_code::kImpedanceCutoffInvalid == 108);
static_assert(error_code::kArrayLengthInvalid == 109);
static_assert(error_code::kTaxelIndexInvalid == 110);
static_assert(error_code::kHandModelMismatch == 111);
static_assert(error_code::kCommandValueInvalid == 112);
static_assert(error_code::kWorkspaceClampInvalid == 113);

static_assert(error_code::kAlreadyConnected == 201);
static_assert(error_code::kNotConnected == 202);
static_assert(error_code::kNotRunning == 204);
static_assert(error_code::kNotHomed == 205);
static_assert(error_code::kHandRunning == 206);
static_assert(error_code::kHandDestroyed == 207);

static_assert(error_code::kInterfaceNotFound == 301);
static_assert(error_code::kSocketPermissionDenied == 302);
static_assert(error_code::kCanNotSupported == 303);
static_assert(error_code::kCanFdNotConfigured == 304);
static_assert(error_code::kInterfaceDown == 305);
static_assert(error_code::kInterfaceOpenFailed == 306);
static_assert(error_code::kOtherMaster == 307);
static_assert(error_code::kAutoNoInterface == 308);
static_assert(error_code::kAutoNoHand == 309);

static_assert(error_code::kNoFirstFrame == 401);
static_assert(error_code::kStopUnconfirmed == 402);
static_assert(error_code::kReceiveLost == 403);
static_assert(error_code::kTransmitFailed == 404);

static_assert(error_code::kNoResponse == 501);
static_assert(error_code::kErrorReported == 502);
static_assert(error_code::kEnableTimeout == 503);
static_assert(error_code::kHomingFailed == 504);
static_assert(error_code::kStopTimeout == 505);
static_assert(error_code::kErrorClearFailed == 506);
static_assert(error_code::kErrorLimitReached == 507);

static_assert(error_code::kThreadStartFailed == 601);
static_assert(error_code::kControlLoopTerminated == 602);

static_assert(error_code::kUnexpectedException == 901);
static_assert(error_code::kInternalError == 902);

// ----------------------------------- Names ----------------------------------

static_assert(same(to_string(HandLifecycle::Faulted), "Faulted"));
static_assert(same(to_string(HomingState::InProgress), "InProgress"));
static_assert(same(to_string(Finger::Baby), "Baby"));
static_assert(same(to_string(TactileArea::Palm), "Palm"));
static_assert(same(to_string(HandModel::Gen2B), "gen2b"));
static_assert(same(to_string(ConnectionMode::TactileIncluded), "tactile_included"));
static_assert(same(to_string(SafetyPolicy::StrictSafe), "strict_safe"));
static_assert(same(to_string(WorkspaceClamp::PreserveFlexion), "preserve_flexion"));
static_assert(same(to_string(CommandMode::JointImpedance), "JointImpedance"));
static_assert(same(to_string(SetpointMode::ActuatorEffort), "ActuatorEffort"));
static_assert(same(to_string(CommandSource::Internal), "Internal"));
static_assert(same(to_string(Alert::Warn), "Warn"));
static_assert(same(to_string(ActuatorIssue::HomingSetHomeTimeout), "HomingSetHomeTimeout"));
static_assert(same(to_string(ActuatorErrorCode::UnderVoltageError), "UnderVoltageError"));
static_assert(parse_hand_model("Gen2B") == HandModel::Gen2B);

// ----------------------------------- Types ----------------------------------

static_assert(std::is_base_of_v<std::runtime_error, Exception>);
static_assert(!std::is_copy_constructible_v<Hand>);
static_assert(std::is_move_constructible_v<Hand>);
static_assert(std::is_move_assignable_v<Hand>);
static_assert(!std::is_copy_constructible_v<HandManager>);
static_assert(std::is_move_constructible_v<HandManager>);
static_assert(std::is_move_assignable_v<HandManager>);
static_assert(std::is_same_v<decltype(Diagnostics::error_code), std::uint16_t>);
static_assert(std::is_same_v<decltype(Diagnostics::rejected_command_count), std::uint64_t>);
static_assert(std::is_same_v<decltype(HandState::timestamp), std::int64_t>);
static_assert(std::is_same_v<decltype(HandInfo::serial_number), std::string>);
static_assert(std::is_same_v<decltype(HandInfo::firmware_version), std::string>);
static_assert(std::is_same_v<decltype(HandInfo::hand_model), std::optional<HandModel>>);
static_assert(std::is_same_v<decltype(LogRecord::time), std::chrono::system_clock::time_point>);
static_assert(std::is_same_v<LogCallback, std::function<void(const LogRecord&)>>);

// set_*() and reset_tactile_bias() answer whether they took the call and never throw
#define AH2_ANSWERS_WITHOUT_THROWING(call)                         \
  static_assert(std::is_same_v<decltype(std::declval<Hand&>().call), bool>); \
  static_assert(noexcept(std::declval<Hand&>().call))
AH2_ANSWERS_WITHOUT_THROWING(set_command(std::declval<const Idle&>()));
AH2_ANSWERS_WITHOUT_THROWING(set_command(std::declval<const JointPositionCommand&>()));
AH2_ANSWERS_WITHOUT_THROWING(set_command(std::declval<const JointImpedanceCommand&>()));
AH2_ANSWERS_WITHOUT_THROWING(set_command(std::declval<const ActuatorPositionCommand&>()));
AH2_ANSWERS_WITHOUT_THROWING(set_command(std::declval<const ActuatorEffortCommand&>()));
AH2_ANSWERS_WITHOUT_THROWING(set_max_effort(0.0));
AH2_ANSWERS_WITHOUT_THROWING(set_max_effort(std::declval<const std::vector<double>&>()));
AH2_ANSWERS_WITHOUT_THROWING(set_controller_config(std::declval<const JointPositionConfig&>()));
AH2_ANSWERS_WITHOUT_THROWING(set_controller_config(std::declval<const JointImpedanceConfig&>()));
AH2_ANSWERS_WITHOUT_THROWING(set_workspace_clamp(WorkspaceClamp::Nearest));
AH2_ANSWERS_WITHOUT_THROWING(set_tactile_bias());
AH2_ANSWERS_WITHOUT_THROWING(reset_tactile_bias());
#undef AH2_ANSWERS_WITHOUT_THROWING

// ----------------------------------- Calls ----------------------------------

[[maybe_unused]] void use_api()
{
  use(kVersionMajor);
  use(kVersionMinor);
  use(kVersionPatch);
  use(std::string(kVersionString));

  // Description
  const HandDescription& gen2_description = get_description(HandModel::Gen2);
  use(gen2_description.model);
  use(gen2_description.actuator_count);
  use(gen2_description.joint_count);
  use(gen2_description.active_joint_count);
  use(gen2_description.finger_count);
  use(gen2_description.taxel_count);
  use(gen2_description.actuator_names[0]);
  use(gen2_description.joint_names[0]);
  use(gen2_description.receive_names[0]);
  use(gen2_description.transmit_names[0]);
  use(gen2_description.fingers[0]);
  use(gen2_description.actuator_finger[0]);
  use(gen2_description.joint_finger[0]);
  use(gen2_description.active_joints[0]);
  use(gen2_description.passive_joints[0]);
  use(gen2_description.tactile_areas[0]);
  use(gen2_description.tactile_area_sizes[0]);

  // Logging
  set_log_level(LogLevel::Info);
  set_log_to_console(false);
  set_log_to_file(true);
  set_log_directory("/tmp/aidin_hand_log");
  flush_log();
  set_log_callback([](const LogRecord& record) {
    use(record.level);
    use(record.time);
    use(record.logger);
    use(record.code);
    use(record.message);
  });
  set_log_callback(nullptr);

  // Config
  HandConfig config{"can0", HandSide::Left, HandModel::Gen2};
  config.interface_name = "auto";
  config.hand_side = HandSide::Right;
  config.hand_model = HandModel::Gen2B;
  config.auto_home = false;
  config.rt_cpu_affinity = 2;
  config.disabled_actuators = {3, 4};
  config.connection_mode = ConnectionMode::TactileExcluded;
  config.actuator_safety_policy = SafetyPolicy::StrictSafe;
  config.tactile_safety_policy = SafetyPolicy::LooseSafe;

  // Ownership
  HandManager manager;
  HandManager moved_manager(std::move(manager));
  manager = std::move(moved_manager);
  Hand hand = manager.create(config);
  Hand moved_hand(std::move(hand));
  hand = std::move(moved_hand);

  // Lifecycle
  try {
    hand.connect();
    hand.home();
    hand.run();
    hand.stop();
    hand.clear_fault();
    hand.disconnect();
  } catch (const Exception& error) {
    const std::uint16_t code = error.code();
    const bool reconnect = can_reconnect(error);
    use(code);
    use(reconnect);
    use(std::string(error.what()));
  }
  use(hand.get_lifecycle());

  // Hand info
  const HandInfo info = hand.get_hand_info();
  use(info.serial_number);
  use(info.firmware_version);
  use(info.hand_model);

  // Commands
  hand.set_command(Idle{});
  const HandDescription& description = hand.get_description();
  JointPositionCommand joint_position(description);
  joint_position.target[0] = 0.1;
  joint_position.clamp(description);
  joint_position.clamp(description, WorkspaceClamp::Nearest);
  hand.set_command(joint_position);
  JointImpedanceCommand joint_impedance(description);
  joint_impedance.target[0] = 0.1;
  joint_impedance.clamp(description);
  joint_impedance.clamp(description, WorkspaceClamp::PreserveFlexion);
  hand.set_command(joint_impedance);
  ActuatorPositionCommand actuator_position(description);
  actuator_position.target[0] = 1000.0;
  hand.set_command(actuator_position);
  ActuatorEffortCommand actuator_effort(description);
  actuator_effort.target[0] = 100.0;
  hand.set_command(actuator_effort);
  use(hand.get_command_mode());

  // Settings
  hand.set_max_effort(500.0);
  auto max_effort = hand.get_max_effort();
  max_effort[0] = 400.0;
  hand.set_max_effort(max_effort);
  JointPositionConfig position_config = hand.get_joint_position_config();
  position_config.filter_enabled = false;
  position_config.cutoff_freq = 5.0;
  position_config.deadband = 0.001;
  hand.set_controller_config(position_config);
  JointImpedanceConfig impedance_config = hand.get_joint_impedance_config();
  impedance_config.stiffness[0] = 0.5;
  impedance_config.filter_enabled = false;
  impedance_config.cutoff_freq = 5.0;
  hand.set_controller_config(impedance_config);
  hand.set_controller_config(JointImpedanceConfig(description));
  hand.set_workspace_clamp(WorkspaceClamp::PreserveFlexion);
  use(hand.get_workspace_clamp());

  // Tactile
  hand.set_tactile_bias();
  hand.reset_tactile_bias();
  const TactileState bias = hand.get_tactile_bias();
  use(bias[TactileArea::Index][0]);
  use(bias.size());

  // State
  HandState state(hand.get_description());
  hand.get_state(state);
  use(state.timestamp);
  use(state.actuators.position_count[0]);
  use(state.actuators.velocity_rpm[0]);
  use(state.actuators.current_mA[0]);
  use(state.joints.position_rad[0]);
  use(state.joints.velocity_rad_s[0]);
  use(state.joints.effort_Nm[0]);
  use(state.tactile[TactileArea::Palm][0]);
  use(state.tactile[Finger::Thumb][0]);
  use(state.tactile[TactileArea::Thumb].size());
  for (std::int32_t taxel : state.tactile) use(taxel);
  use(state.commanded.command_mode);
  use(state.commanded.target[0]);
  use(state.commanded.setpoint_mode);
  use(state.commanded.setpoint[0]);
  use(state.commanded.source);

  // Diagnostics
  Diagnostics diagnostics(hand.get_description());
  hand.get_diagnostics(diagnostics);
  use(diagnostics.alert);
  use(diagnostics.lifecycle);
  use(diagnostics.homing_state);
  use(diagnostics.error_code);
  use(can_reconnect(diagnostics.error_code));
  use(diagnostics.actuator_health[0].enabled);
  use(diagnostics.actuator_health[0].issue);
  use(diagnostics.actuator_health[0].actuator_error_code);
  const CommsHealth& comms = diagnostics.comms_health;
  use(comms.receive_status[0]);
  use(comms.receive_interval_ms[0]);
  use(comms.transmit_status[0]);
  use(comms.transmit_interval_ms[0]);
  use(to_string(CommsStatus::Lost));
  use(to_string(CommsStatus::Failed));
  use(hand.get_description().receive_names[0]);
  use(hand.get_description().transmit_names[0]);
  Diagnostics reused_diagnostics(hand.get_description());
  hand.get_diagnostics(reused_diagnostics);
  const LoopHealth& loop = diagnostics.loop_health;
  use(loop.cycles);
  use(loop.deadline_misses);
  use(loop.period_ms);
  use(loop.compute_ms);
  use(diagnostics.rejected_command_count);

  // Kinematics
  std::vector<double> joint;
  std::vector<double> task;
  std::vector<int> encoder;
  fk_actuator_to_joint(HandModel::Gen2, encoder, joint);
  fk_actuator_to_task(HandModel::Gen2, encoder, task);
  ik_joint_to_actuator(HandModel::Gen2, joint, encoder);
  ik_task_to_joint(HandModel::Gen2, task, joint);
  ik_oriented_task_to_joint(HandModel::Gen2, task, joint);

  // Errors made by hand
  const Exception plain(error_code::kInternalError, "message");
  const Exception sided(HandSide::Left, error_code::kInternalError, "message");
  use(can_reconnect(plain));
  use(sided.code());

  manager.destroy(hand);
  manager.destroy_all();
}

}  // namespace

int main(int argc, char**)
{
  // Never true, yet every call above must link
  if (argc < 0) use_api();
  return 0;
}
