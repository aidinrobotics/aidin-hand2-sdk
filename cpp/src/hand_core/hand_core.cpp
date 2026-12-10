#include "hand_core/hand_core.hpp"

#include <time.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <string>
#include <system_error>

#include <aidin_hand2/version.hpp>

#include "hand_core/lifecycle/action_check.hpp"
#include "hand_core/model/model_composition.hpp"
#include "hand_core/util/monotonic_clock.hpp"
#include "hand_core/kinematics/joint_clamp.hpp"
#include "logging/log.hpp"

// HandCore is split by the thread that runs the code
//   hand_core.cpp                               the user thread
//   threads/hand_core_control_thread.cpp        the RT thread
//   threads/hand_core_event_logging_thread.cpp  the event logging thread

namespace aidin_hand2
{

namespace
{

// 0.1% of rated current
constexpr double kDefaultMaxEffort = 1000.0;
constexpr double kMaxEffortLimit   = 2000.0;

// Matches kEnableTimeoutCycles of the homing sequence
constexpr long kEnableTimeoutNanoseconds = 4000000000L;

// Longer than kStopTimeoutMs, after which the RT loop faults the hand
constexpr long kStopWaitNanoseconds = 2000000000L;

// How long clear_fault() gives the fault reset
constexpr long kErrorClearTimeoutNanoseconds = 1000000000L;

// Long enough for a connect() right after power-on, logged every kWaitReportNanoseconds
constexpr long kFirstFrameTimeoutNanoseconds = 10000000000L;
constexpr long kWaitReportNanoseconds = 1000000000L;

// Longer than kSettleMs, which follows the first frames
constexpr long kSettleWaitNanoseconds = 2000000000L;

// A wait_observed() epoch that no interrupt() reaches
constexpr std::uint64_t kNoInterrupt = std::numeric_limits<std::uint64_t>::max();

// From here up a failure comes from the CAN side, the hand or the SDK
// Below it a failure comes from the caller's arguments or call order
constexpr std::uint16_t kFirstDeviceErrorCode = 300;

// Off only under AIDIN_HAND2_WORKSPACE_CLAMP=0
bool workspace_clamp_enabled(HandSide side);

// Non-finite values must not reach a static_cast
template <class Values>
bool all_finite(const Values& values);

// E107 or E108 unless joint stiffness is in [0, 1] and cutoff_freq >= 0, all finite, 0 when valid
std::uint16_t joint_impedance_refusal(const JointImpedanceConfig& config);

bool is_command_valid(const JointPositionCommand& command);
bool is_command_valid(const JointImpedanceCommand& command);
bool is_command_valid(const ActuatorPositionCommand& command);
bool is_command_valid(const ActuatorEffortCommand& command);

// The words of a refused set_*() call, in HandCore::SetCall order
// action is the row whose refusals the call shares, any row for max effort and config, which
// reach it with E207 only
struct SetCallWords {
  const char* phrase;
  const char* array;
  HandAction action;
};
constexpr SetCallWords kSetCallWords[] = {
    {"set command", "target", HandAction::SetCommand},
    {"set max effort", "limit", HandAction::SetCommand},
    {"set controller config", "stiffness", HandAction::SetCommand},
    {"set tactile bias", "", HandAction::SetTactileBias},
    {"reset tactile bias", "", HandAction::ResetTactileBias},
    {"set workspace clamp", "", HandAction::SetCommand},
};

// Lost, and Inactive once the settle time has passed
bool frame_missing(CommsStatus status, bool settled);

// The actuator errors a hand policy lets run() and home() clear on the way
// clear_fault() may leave them behind
bool tolerated_error(SafetyPolicy policy, ActuatorErrorCode code);

// Tactile frames receive_status shows as Lost, bit i being canfd::StateFrame i
std::uint16_t lost_tactile_frames(const std::array<CommsStatus, kFrameCapacity>& receive);

// Actuators diagnostics marks NoResponse
std::array<bool, kActuatorCount> silent_actuators(const DiagnosticsSnapshot& diagnostics);

}  // namespace

// ------------------------------- Construction -------------------------------

HandCore::HandCore(const HandConfig& config)
: HandCore(config, composition_of(config.hand_model))
{
}

HandCore::HandCore(const HandConfig& config, const ModelComposition& composition)
: comms_(config, composition.description().actuator_count),
  rt_cpu_affinity_(config.rt_cpu_affinity),
  auto_home_(config.auto_home),
  workspace_clamp_enabled_(workspace_clamp_enabled(config.hand_side)),
  connection_mode_(config.connection_mode),
  actuator_safety_policy_(config.actuator_safety_policy),
  tactile_safety_policy_(config.tactile_safety_policy),
  interface_name_(config.interface_name),
  hand_side_(config.hand_side),
  hand_model_(config.hand_model),
  solver_(composition.solver),
  actuator_(composition.actuator),
  description_(composition.description()),
  joint_position_controller_(kPeriodNanoseconds, composition.solver),
  joint_impedance_controller_(kPeriodNanoseconds, composition.solver, composition.hard_stiffness,
                              composition.actuator)
{
  // The RT loop's first cycle reads Idle at the default effort
  staging_command_.max_effort_pct.fill(kDefaultMaxEffort);
  command_buffer_.write(staging_command_);

  // The model's default gains, which connect() puts on the wire with the staged command
  staging_controller_config_.joint_impedance = to_settings(JointImpedanceConfig(description_));

  exit_slot_ = acquire_exit_slot(hand_side_, this, [](void* core) { static_cast<HandCore*>(core)->close(); });
  if (exit_slot_ == nullptr) {
    log_warn(hand_side_, "too many hands in this process, this one is not stopped if the program ends abruptly");
  }
}

HandCore::~HandCore()
{
  close();
  release_exit_slot(exit_slot_);
}

// -------------------------------- Connection --------------------------------

Status HandCore::connect()
{
  std::lock_guard<std::mutex> lock(transition_mutex_);
  if (Status allowed = check_allowed(HandAction::Connect); !allowed.ok()) {
    return allowed;
  }
  if (lifecycle_.load() == HandLifecycle::Connected) {
    log_info(hand_side_, "already connected");
    return {};
  }
  if (Status opened = open_link("connect hand"); !opened.ok()) {
    return finish_call(opened, "connect hand");
  }
  transition_to(HandLifecycle::Connected);
  return {};
}

Status HandCore::disconnect()
{
  interrupt("a disconnect request");
  std::lock_guard<std::mutex> lock(transition_mutex_);
  if (Status allowed = check_allowed(HandAction::Disconnect); !allowed.ok()) {
    return allowed;
  }
  if (lifecycle_.load() == HandLifecycle::Disconnected) {
    log_info(hand_side_, "already disconnected");
    return {};
  }

  // The staged command is voided, also when the stop below is not confirmed
  reset_command_to_idle();

  // A running hand stops before the link closes
  // An unconfirmed stop still closes and fails the call, Faulted only closes
  Status stopped{};
  const HandLifecycle observed = lifecycle_.load();
  if (observed != HandLifecycle::Faulted && (observed == HandLifecycle::Running || stop_pending_.load())) {
    stopped = stop_control("disconnect hand");
  }
  close_link();
  if (!stopped.ok()) {
    // The link is closed either way, so the message states the disconnect and the stop failure
    if (stopped.code != error_code::kInternalError) {
      stopped.message = "disconnected without stop confirmation: " + stop_failure_reason(stopped.code);
    }
    return log_failure(stopped);
  }
  log_info(hand_side_, "disconnected");
  return {};
}

Status HandCore::clear_fault()
{
  std::lock_guard<std::mutex> lock(transition_mutex_);
  if (Status allowed = check_allowed(HandAction::ClearFault); !allowed.ok()) {
    return allowed;
  }
  const std::uint64_t epoch = requested_interrupt_epoch_.load();
  const bool faulted = lifecycle_.load() == HandLifecycle::Faulted;
  const std::uint16_t previous_code = faulted ? fault_cause_.code : 0;
  clear_recorded_issues();

  // From Faulted, reopen without a stop and void the staged command
  if (faulted) {
    log_info(hand_side_, "clearing fault (was E" + std::to_string(previous_code) + ")");
    reset_command_to_idle();
    close_link();
    Status opened = open_link("clear fault");
    if (opened.ok()) opened = wait_settled("clear fault", epoch);
    if (opened.code == error_code::kInterrupted) {
      // Faulted again with its earlier cause, for the interrupting call to act on
      close_link();
      fault_cause_ = {previous_code, 0, 0};
      lifecycle_.store(HandLifecycle::Faulted, std::memory_order_release);
      return finish_call(opened, "clear fault");
    }
    if (!opened.ok()) {
      close_link();
      // Logged here before Faulted, with no RT loop left to write a fault record
      (void)log_failure(opened);
      fault_cause_ = {opened.code, 0, 0};
      lifecycle_.store(HandLifecycle::Faulted, std::memory_order_release);
      log_critical(hand_side_, opened.code, "fault clear failed: " + opened.message);
      return opened;
    }
  } else if (Status settled = wait_settled("clear fault", epoch); !settled.ok()) {
    return finish_call(settled, "clear fault");
  }

  if (Status cleared = clear_actuator_errors(); !cleared.ok()) {
    // From Faulted the hand goes back to Faulted with this cause, from Connected it stays
    if (faulted && lifecycle_.load() != HandLifecycle::Faulted) {
      request_fault_code_.store(cleared.code);
      (void)wait_observed(HandLifecycle::Faulted, kStopWaitNanoseconds, kNoInterrupt);
    }
    if (faulted) log_critical(hand_side_, cleared.code, "fault clear failed: " + cleared.message);
    return log_failure(cleared);
  }
  log_info(hand_side_, faulted ? "fault cleared (was E" + std::to_string(previous_code) + ")"
                               : std::string("no actuator error to clear"));
  return {};
}

void HandCore::close()
{
  if (request_destroy_.exchange(true)) {
    return;
  }
  interrupt("hand destroy");
  std::lock_guard<std::mutex> lock(transition_mutex_);

  // A running hand stops before the link closes, a faulted one is sent nothing
  const HandLifecycle observed = lifecycle_.load();
  if (observed != HandLifecycle::Faulted && (observed == HandLifecycle::Running || stop_pending_.load())) {
    if (Status stopped = stop_control("stop hand"); !stopped.ok()) {
      // destroy() has no caller to throw to
      log_critical(hand_side_, stopped.code, stopped.message);
    }
  }
  stop_control_loop();

  // After the RT thread has ended, the logging thread drains what is left
  event_logging_running_.store(false);
  if (event_logging_thread_.joinable()) {
    event_logging_thread_.join();
  }
  comms_.deactivate();
  lifecycle_.store(HandLifecycle::Disconnected);

  // Only a session that actually observed something
  if (check_first_frame_.load()) {
    log_info(hand_side_, "hand destroyed");
  }
}

// -------------------------------- Operation ---------------------------------

Status HandCore::run()
{
  std::lock_guard<std::mutex> lock(transition_mutex_);
  if (Status allowed = check_allowed(HandAction::Run); !allowed.ok()) {
    return allowed;
  }
  if (connection_mode_ == ConnectionMode::TactileOnly) {
    return {error_code::kTactileOnly, "cannot run hand: connection mode is tactile only"};
  }
  // auto_home makes run() home first, and home() ends in Running on its own
  // Without it the hand runs unhomed, and set_command stays refused until home() succeeds
  if (auto_home_ && homing_state_.load() != HomingState::Succeeded) {
    return finish_call(home_locked(), "run hand");
  }
  if (requested_lifecycle_.load() == HandLifecycle::Running &&
      lifecycle_.load() == HandLifecycle::Running) {
    log_info(hand_side_, "already running");
    return {};
  }
  return finish_call(enable_control(), "run hand");
}

Status HandCore::stop()
{
  // Requested before taking the lock, which a run() or home() on another thread may hold
  if (requested_lifecycle_.load() == HandLifecycle::Running) {
    stop_pending_.store(true);
    requested_lifecycle_.store(HandLifecycle::Connected);
  }
  interrupt("a stop request");
  std::lock_guard<std::mutex> lock(transition_mutex_);
  if (Status allowed = check_allowed(HandAction::Stop); !allowed.ok()) {
    return allowed;
  }
  // Only a confirmed stop is a no-op, a pending one is waited for again
  if (lifecycle_.load() == HandLifecycle::Connected && !stop_pending_.load()) {
    log_info(hand_side_, "already stopped");
    return {};
  }
  reset_command_to_idle();
  if (Status stopped = stop_control("stop hand"); !stopped.ok()) {
    return log_failure(stopped);
  }
  log_info(hand_side_, "control stopped");
  return {};
}

Status HandCore::home()
{
  std::lock_guard<std::mutex> lock(transition_mutex_);
  return finish_call(home_locked(), "home hand");
}

bool HandCore::is_homing() const
{
  return request_homing_.load() || active_homing_.load();
}

// --------------------------------- Command ----------------------------------

Status HandCore::set_command(const Idle& command)
{
  if (const std::uint16_t refused = refusal(HandAction::SetCommand); refused != 0) {
    return refuse(SetCall::Command, refused);
  }
  std::lock_guard<std::mutex> lock(staging_mutex_);
  staging_command_.controller = command;
  command_buffer_.write(staging_command_);
  active_hold_.store(false);
  return {};
}

// A wrong target length is refused in any lifecycle and never counted as rejected
// The checks, the conversion and a refusal that is not logged allocate nothing

Status HandCore::set_command(const JointPositionCommand& command)
{
  const std::size_t expected = description_.active_joint_count;
  if (command.target.size() != expected) {
    return refuse(SetCall::Command, error_code::kArrayLengthInvalid, command.target.size(), expected);
  }
  if (const std::uint16_t refused = refusal(HandAction::SetCommand); refused != 0) {
    return refuse(SetCall::Command, refused);
  }
  if (!is_command_valid(command)) return refuse_invalid_command();

  // Pull the target into the reachable workspace before storing
  JointPositionTarget target = to_target(command);
  if (workspace_clamp_enabled_) clamp_active_joint_targets(target.target, workspace_clamp_.load());
  std::lock_guard<std::mutex> lock(staging_mutex_);
  staging_command_.controller = target;
  command_buffer_.write(staging_command_);
  active_hold_.store(false);
  return {};
}

Status HandCore::set_command(const JointImpedanceCommand& command)
{
  const std::size_t expected = description_.active_joint_count;
  if (command.target.size() != expected) {
    return refuse(SetCall::Command, error_code::kArrayLengthInvalid, command.target.size(), expected);
  }
  if (const std::uint16_t refused = refusal(HandAction::SetCommand); refused != 0) {
    return refuse(SetCall::Command, refused);
  }
  if (!is_command_valid(command)) return refuse_invalid_command();

  JointImpedanceTarget target = to_target(command);
  if (workspace_clamp_enabled_) clamp_active_joint_targets(target.target, workspace_clamp_.load());
  std::lock_guard<std::mutex> lock(staging_mutex_);
  staging_command_.controller = target;
  command_buffer_.write(staging_command_);
  active_hold_.store(false);
  return {};
}

Status HandCore::set_command(const ActuatorPositionCommand& command)
{
  const std::size_t expected = description_.actuator_count;
  if (command.target.size() != expected) {
    return refuse(SetCall::Command, error_code::kArrayLengthInvalid, command.target.size(), expected);
  }
  if (const std::uint16_t refused = refusal(HandAction::SetCommand); refused != 0) {
    return refuse(SetCall::Command, refused);
  }
  if (!is_command_valid(command)) return refuse_invalid_command();
  // Only a caller's target is raised to kMinTargetCount
  ActuatorPositionTarget target = to_target(command);
  for (std::size_t i = 0; i < expected && i < target.target.size(); ++i) {
    target.target[i] = std::max(target.target[i], static_cast<double>(kMinTargetCount));
  }
  std::lock_guard<std::mutex> lock(staging_mutex_);
  staging_command_.controller = target;
  command_buffer_.write(staging_command_);
  active_hold_.store(false);
  return {};
}

Status HandCore::set_command(const ActuatorEffortCommand& command)
{
  const std::size_t expected = description_.actuator_count;
  if (command.target.size() != expected) {
    return refuse(SetCall::Command, error_code::kArrayLengthInvalid, command.target.size(), expected);
  }
  if (const std::uint16_t refused = refusal(HandAction::SetCommand); refused != 0) {
    return refuse(SetCall::Command, refused);
  }
  if (!is_command_valid(command)) return refuse_invalid_command();
  std::lock_guard<std::mutex> lock(staging_mutex_);
  staging_command_.controller = to_target(command);
  command_buffer_.write(staging_command_);
  active_hold_.store(false);
  return {};
}

// ---------------------------------- Config ----------------------------------

Status HandCore::set_max_effort(double limit)
{
  if (request_destroy_.load()) return refuse(SetCall::MaxEffort, error_code::kHandDestroyed);
  if (!std::isfinite(limit)) return refuse(SetCall::MaxEffort, error_code::kMaxEffortInvalid);
  std::array<double, kActuatorCount> clamped{};
  std::fill_n(clamped.begin(), std::min(description_.actuator_count, clamped.size()),
              std::clamp(limit, 0.0, kMaxEffortLimit));
  stage_max_effort(clamped);
  return {};
}

Status HandCore::set_max_effort(const std::vector<double>& limit)
{
  if (request_destroy_.load()) return refuse(SetCall::MaxEffort, error_code::kHandDestroyed);
  const std::size_t expected = description_.actuator_count;
  if (limit.size() != expected) {
    return refuse(SetCall::MaxEffort, error_code::kArrayLengthInvalid, limit.size(), expected);
  }
  if (!all_finite(limit)) return refuse(SetCall::MaxEffort, error_code::kMaxEffortInvalid);
  std::array<double, kActuatorCount> clamped{};
  for (std::size_t i = 0; i < expected && i < clamped.size(); ++i) {
    clamped[i] = std::clamp(limit[i], 0.0, kMaxEffortLimit);
  }
  stage_max_effort(clamped);
  return {};
}

Status HandCore::set_controller_config(const JointPositionConfig& config)
{
  if (request_destroy_.load()) return refuse(SetCall::ControllerConfig, error_code::kHandDestroyed);
  if (!std::isfinite(config.cutoff_freq) || config.cutoff_freq < 0.0 ||
      !std::isfinite(config.deadband) || config.deadband < 0.0) {
    return refuse(SetCall::ControllerConfig, error_code::kJointPositionConfigInvalid);
  }
  std::lock_guard<std::mutex> lock(staging_mutex_);
  staging_controller_config_.joint_position = config;
  controller_config_buffer_.write(staging_controller_config_);
  return {};
}

Status HandCore::set_controller_config(const JointImpedanceConfig& config)
{
  if (request_destroy_.load()) return refuse(SetCall::ControllerConfig, error_code::kHandDestroyed);
  const std::size_t expected = description_.active_joint_count;
  if (config.stiffness.size() != expected) {
    return refuse(SetCall::ControllerConfig, error_code::kArrayLengthInvalid, config.stiffness.size(), expected);
  }
  if (const std::uint16_t refused = joint_impedance_refusal(config); refused != 0) {
    return refuse(SetCall::ControllerConfig, refused);
  }
  std::lock_guard<std::mutex> lock(staging_mutex_);
  staging_controller_config_.joint_impedance = to_settings(config);
  controller_config_buffer_.write(staging_controller_config_);
  return {};
}

Status HandCore::set_workspace_clamp(WorkspaceClamp mode)
{
  if (request_destroy_.load()) return refuse(SetCall::WorkspaceClamp, error_code::kHandDestroyed);
  if (mode != WorkspaceClamp::PreserveFlexion && mode != WorkspaceClamp::Nearest) {
    return refuse(SetCall::WorkspaceClamp, error_code::kWorkspaceClampInvalid);
  }
  workspace_clamp_.store(mode);
  return {};
}

std::vector<double> HandCore::max_effort() const
{
  std::lock_guard<std::mutex> lock(staging_mutex_);
  const auto& limit = staging_command_.max_effort_pct;
  const std::size_t count = std::min(description_.actuator_count, limit.size());
  return std::vector<double>(limit.begin(), limit.begin() + static_cast<std::ptrdiff_t>(count));
}

JointPositionConfig HandCore::joint_position_config() const
{
  std::lock_guard<std::mutex> lock(staging_mutex_);
  return staging_controller_config_.joint_position;
}

JointImpedanceConfig HandCore::joint_impedance_config() const
{
  std::lock_guard<std::mutex> lock(staging_mutex_);
  return to_public(staging_controller_config_.joint_impedance, description_);
}

// --------------------------------- Tactile ----------------------------------

Status HandCore::set_tactile_bias()
{
  if (const std::uint16_t refused = refusal(HandAction::SetTactileBias); refused != 0) {
    return refuse(SetCall::SetTactileBias, refused);
  }
  request_tactile_bias_.store(TactileBiasRequest::Set);
  return {};
}

Status HandCore::reset_tactile_bias()
{
  if (const std::uint16_t refused = refusal(HandAction::ResetTactileBias); refused != 0) {
    return refuse(SetCall::ResetTactileBias, refused);
  }
  request_tactile_bias_.store(TactileBiasRequest::Reset);
  return {};
}

// ------------------------------- Observation --------------------------------

void HandCore::state(HandState& out) const
{
  if (request_destroy_.load()) {
    throw_if_error(hand_side_, hand_destroyed());
  }
  std::lock_guard<std::mutex> lock(observation_mutex_);
  HandSnapshot latest{};
  if (state_buffer_.read(latest)) {
    last_state_ = latest;
  }
  to_public(last_state_, description_, out);
}

TactileState HandCore::tactile_bias() const
{
  if (request_destroy_.load()) {
    throw_if_error(hand_side_, hand_destroyed());
  }
  std::lock_guard<std::mutex> lock(observation_mutex_);
  TactileSnapshot latest{};
  if (tactile_bias_buffer_.read(latest)) last_tactile_bias_ = latest;
  TactileState out(description_);
  to_public(last_tactile_bias_, description_, out);
  return out;
}

void HandCore::diagnostics(Diagnostics& out) const
{
  if (request_destroy_.load()) {
    throw_if_error(hand_side_, hand_destroyed());
  }
  to_public(read_diagnostics(), description_, out);
}

HandInfo HandCore::hand_info() const
{
  if (request_destroy_.load()) {
    throw_if_error(hand_side_, hand_destroyed());
  }
  std::lock_guard<std::mutex> lock(staging_mutex_);
  return staging_hand_info_;
}

CommandMode HandCore::command_mode() const
{
  std::lock_guard<std::mutex> lock(staging_mutex_);
  return to_command_mode(staging_command_.controller);
}

DiagnosticsSnapshot HandCore::read_diagnostics() const
{
  DiagnosticsSnapshot diagnostics{};
  {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    DiagnosticsSnapshot latest{};
    if (diagnostics_buffer_.read(latest)) last_diagnostics_ = latest;
    diagnostics = last_diagnostics_;
  }
  // Loaded before fault_cause_, which is read only after Faulted has been seen
  diagnostics.lifecycle = lifecycle_.load();
  diagnostics.error_code = diagnostics.lifecycle == HandLifecycle::Faulted ? fault_cause_.code : 0;
  add_recorded_values(diagnostics);

  AlertContext context{};
  context.connection_mode = connection_mode_;
  context.disabled = comms_.disabled_actuators();
  context.settled = check_settled_.load(std::memory_order_acquire);
  diagnostics.alert = compute_alert(diagnostics, context);
  return diagnostics;
}

void HandCore::add_recorded_values(DiagnosticsSnapshot& diagnostics) const noexcept
{
  diagnostics.homing_state = homing_state_.load();
  diagnostics.rejected_command_count = count_rejected_command_.load(std::memory_order_relaxed);
  for (std::size_t i = 0; i < kActuatorCount; ++i) {
    const ActuatorIssue recorded = result_issue_[i].load(std::memory_order_relaxed);
    if (recorded != ActuatorIssue::None) diagnostics.actuator_health[i].issue = recorded;
  }
}

Alert HandCore::compute_alert(const DiagnosticsSnapshot& diagnostics, const AlertContext& context)
{
  if (diagnostics.lifecycle == HandLifecycle::Disconnected) return Alert::None;
  if (diagnostics.lifecycle == HandLifecycle::Faulted) return Alert::Error;

  // A command not going out is an error whatever the mode
  for (const CommsStatus transmit : diagnostics.comms_health.transmit_status) {
    if (transmit == CommsStatus::Failed) return Alert::Error;
  }

  // canfd::StateFrame order, the hand frames before Thumb and the tactile frames from it
  const auto& receive = diagnostics.comms_health.receive_status;
  const auto first_tactile = static_cast<std::size_t>(canfd::StateFrame::Thumb);
  bool warn = false;

  if (context.connection_mode != ConnectionMode::TactileOnly) {
    for (std::size_t frame = 0; frame < first_tactile; ++frame) {
      if (frame_missing(receive[frame], context.settled)) return Alert::Error;
    }
    const bool running = diagnostics.lifecycle == HandLifecycle::Running;
    for (std::size_t i = 0; i < kActuatorCount; ++i) {
      if (context.disabled[i]) continue;
      const ActuatorHealth& actuator = diagnostics.actuator_health[i];
      if (actuator.issue != ActuatorIssue::None) return Alert::Error;
      if (running && !actuator.enabled) return Alert::Error;
      if (actuator.actuator_error_code != ActuatorErrorCode::None) warn = true;
    }
  }

  if (context.connection_mode != ConnectionMode::TactileExcluded) {
    for (std::size_t frame = first_tactile; frame < canfd::kStateFrameCount; ++frame) {
      if (frame_missing(receive[frame], context.settled)) warn = true;
    }
  }

  if (diagnostics.loop_health.period_ms >= kSlowLoopPeriodMs) warn = true;
  return warn ? Alert::Warn : Alert::None;
}

// ----------------------------- State transition -----------------------------

Status HandCore::check_allowed(HandAction action) const
{
  const std::uint16_t code = refusal(action);
  if (code == 0) return {};
  return {code, refusal_message(action, code)};
}

std::uint16_t HandCore::refusal(HandAction action) const noexcept
{
  const HandLifecycle observed = lifecycle_.load();
  const bool homed = homing_state_.load() == HomingState::Succeeded;
  const std::uint16_t fault_code = observed == HandLifecycle::Faulted ? fault_cause_.code : 0;
  return action_refusal(action, requested_lifecycle_.load(), observed, request_destroy_.load(), fault_code, homed);
}

std::string HandCore::refusal_message(HandAction action, std::uint16_t code) const
{
  std::string message = action_refusal_message(action, code);

  // The refusal of an actuator fault names the actuators
  const ActuatorIssue marked = code == error_code::kErrorLimitReached ? ActuatorIssue::ErrorLimitReached
                               : code == error_code::kErrorClearFailed ? ActuatorIssue::ErrorClearFailed
                                                                       : ActuatorIssue::None;
  if (marked != ActuatorIssue::None && !message.empty() && message.back() == ')') {
    const DiagnosticsSnapshot latest = read_diagnostics();
    std::string list;
    for (std::size_t i = 0; i < kActuatorCount; ++i) {
      const ActuatorHealth& actuator = latest.actuator_health[i];
      if (actuator.issue != marked) continue;
      if (!list.empty()) list += ", ";
      list += std::to_string(i) + " " +
              (actuator.actuator_error_code == ActuatorErrorCode::None ? "EnableLost" : to_string(actuator.actuator_error_code));
    }
    if (!list.empty()) message.insert(message.size() - 1, ": " + list);
  }
  return message;
}

Status HandCore::refuse(SetCall call, std::uint16_t code, std::size_t given, std::size_t expected)
{
  std::uint64_t left_out = 0;
  if (take_rejection(rejection_logs_[static_cast<std::size_t>(call)], 0, code, left_out)) {
    log_rejection(hand_side_, code, rejection_message(call, code, given, expected), left_out);
  }
  return {code, {}};
}

Status HandCore::refuse_invalid_command()
{
  count_rejected_command_.fetch_add(1, std::memory_order_relaxed);
  return refuse(SetCall::Command, error_code::kCommandValueInvalid);
}

std::string HandCore::rejection_message(SetCall call, std::uint16_t code, std::size_t given,
                                        std::size_t expected) const
{
  const SetCallWords& words = kSetCallWords[static_cast<std::size_t>(call)];
  switch (code) {
    case error_code::kArrayLengthInvalid:
      return std::string("cannot ") + words.phrase + ": " + words.array + " has " + std::to_string(given) +
             " values, expected " + std::to_string(expected);
    case error_code::kMaxEffortInvalid:
      return "cannot set max effort: limit contains NaN/Inf";
    case error_code::kJointPositionConfigInvalid:
      return "cannot set controller config: joint position cutoff_freq and deadband must be finite and >= 0";
    case error_code::kImpedanceStiffnessInvalid:
      return "cannot set controller config: joint impedance stiffness must be finite and in [0, 1]";
    case error_code::kImpedanceCutoffInvalid:
      return "cannot set controller config: joint impedance cutoff_freq must be finite and >= 0";
    case error_code::kCommandValueInvalid:
      return "cannot set command: target contains NaN/Inf or a value out of range";
    case error_code::kWorkspaceClampInvalid:
      return "cannot set workspace clamp: mode is not a WorkspaceClamp value";
    default:
      // The lifecycle refusals, max effort and config having only E207 among them
      return refusal_message(words.action, code);
  }
}

Status HandCore::open_link(const char* operation)
{
  const std::uint64_t epoch = requested_interrupt_epoch_.load();

  // A failure to open shows no frames from an earlier link
  check_frames_seen_.store(0);

  // The CAN layer's message already names the interface and the failure
  const Status activated = comms_.activate();
  if (!activated.ok()) {
    return {activated.code, std::string("cannot ") + operation + ": " + activated.message};
  }

  // "auto" may have resolved to a real channel
  interface_name_ = comms_.interface_name();

  check_first_frame_.store(false);
  check_settled_.store(false);
  check_other_master_.store(false);
  reset_fault_state();
  clear_recorded_issues();

  // Every new link starts unhomed
  homing_state_.store(HomingState::NotRun);

  republish_staged();

  // Signals the app left at their default now quick stop the hand before they act
  // The threads started here block them, the app's threads receive them
  guard_default_signals();
  const sigset_t app_signal_mask = block_guarded_signals();

  // Set before the RT thread starts, the loop exits on Disconnected
  requested_lifecycle_.store(HandLifecycle::Connected);
  try {
    if (!event_logging_thread_.joinable()) {
      event_logging_running_.store(true);
      event_logging_thread_ = std::thread(&HandCore::run_event_logging_loop, this);
    }
    rt_thread_ = std::thread(&HandCore::run_control_loop, this);
    restore_signal_mask(app_signal_mask);
  } catch (const std::system_error& thread_failure) {
    restore_signal_mask(app_signal_mask);
    requested_lifecycle_.store(HandLifecycle::Disconnected);
    lifecycle_.store(HandLifecycle::Disconnected);
    event_logging_running_.store(false);
    if (event_logging_thread_.joinable()) event_logging_thread_.join();
    comms_.deactivate();
    return {error_code::kThreadStartFailed,
            std::string("cannot ") + operation + ": failed to start SDK threads (" + thread_failure.what() + ")"};
  }

  // state() is never blank once this succeeds
  if (const Status observed = wait_first_frame(operation, epoch); !observed.ok()) {
    close_link();
    return observed;
  }

  std::optional<HandModel> reported_model;
  {
    std::lock_guard<std::mutex> lock(staging_mutex_);
    reported_model = staging_hand_info_.hand_model;
  }
  if (const Status model = check_hand_model(operation, hand_model_, reported_model); !model.ok()) {
    close_link();
    return model;
  }
  return {};
}

void HandCore::close_link()
{
  stop_control_loop();
  comms_.deactivate();
  check_first_frame_.store(false);
  check_settled_.store(false);
  stop_pending_.store(false);
  lifecycle_.store(HandLifecycle::Disconnected);
}

void HandCore::interrupt(const char* by)
{
  requested_interrupt_by_.store(by);
  requested_interrupt_epoch_.fetch_add(1);
}

void HandCore::request_control(bool hold)
{
  const HandLifecycle requested = requested_lifecycle_.load();
  if (requested == HandLifecycle::Running && lifecycle_.load() == HandLifecycle::Running) {
    return;
  }
  // Idle, torque-free, until the RT loop fills the hold
  reset_command_to_idle();
  request_hold_.store(hold);
  requested_lifecycle_.store(HandLifecycle::Running);
}

Status HandCore::enable_control()
{
  const std::uint64_t epoch = requested_interrupt_epoch_.load();
  clear_recorded_issues();
  if (Status settled = wait_settled("run hand", epoch); !settled.ok()) {
    return settled;
  }
  if (Status ready = check_start("run hand"); !ready.ok()) {
    return ready;
  }
  request_control(true);
  switch (wait_observed(HandLifecycle::Running, kEnableTimeoutNanoseconds, epoch)) {
    case WaitResult::Reached:
      transition_to(HandLifecycle::Running);
      return {};
    case WaitResult::Faulted:
      return check_allowed(HandAction::Run);
    case WaitResult::Interrupted:
      return return_to_connected({error_code::kInterrupted, std::string("cannot run hand: interrupted by ") +
                                                                requested_interrupt_by_.load()});
    case WaitResult::TimedOut:
      break;
  }
  // EnableTimeout only on error-free actuators, those with an error go to the fault reset
  const DiagnosticsSnapshot latest = read_diagnostics();
  const std::array<bool, kActuatorCount>& disabled = comms_.disabled_actuators();
  for (std::size_t i = 0; i < kActuatorCount; ++i) {
    const ActuatorHealth& actuator = latest.actuator_health[i];
    if (!disabled[i] && !actuator.enabled && actuator.actuator_error_code == ActuatorErrorCode::None) {
      record_issue(i, ActuatorIssue::EnableTimeout);
    }
  }
  return return_to_connected({error_code::kEnableTimeout,
                              "cannot run hand: actuators did not reach operation enabled within " +
                                  std::to_string(kEnableTimeoutNanoseconds / 1000000L) + " ms"});
}

Status HandCore::home_locked()
{
  const std::uint64_t epoch = requested_interrupt_epoch_.load();
  if (Status started = start_homing_locked(epoch); !started.ok()) {
    return started;
  }
  bool interrupted = false;
  while (is_homing()) {
    if (lifecycle_.load() == HandLifecycle::Faulted) {
      return check_allowed(HandAction::Home);
    }
    if (requested_interrupt_epoch_.load() != epoch) {
      interrupted = true;
      break;
    }
    timespec poll{0, 1000000L};
    nanosleep(&poll, nullptr);
  }
  if (interrupted) {
    return return_to_connected({error_code::kInterrupted, std::string("cannot home hand: interrupted by ") +
                                                              requested_interrupt_by_.load()});
  }
  if (result_homing_.load()) {
    // The RT completion point already stored the homing state and logged it
    return {};
  }
  if (lifecycle_.load() == HandLifecycle::Faulted) {
    return check_allowed(HandAction::Home);
  }

  // The reason is in the RT log of the failure
  const char* phase = homing_phase_label(comms_.last_homing_failure_phase());
  const std::string actuators = actuator_list(comms_.last_homing_failed_actuators());
  return return_to_connected({error_code::kHomingFailed, std::string("cannot home hand: homing failed at ") +
                                                             phase + " (actuators " + actuators + ")"});
}

Status HandCore::start_homing_locked(std::uint64_t epoch)
{
  if (Status allowed = check_allowed(HandAction::Home); !allowed.ok()) {
    return allowed;
  }
  if (connection_mode_ == ConnectionMode::TactileOnly) {
    return {error_code::kTactileOnly, "cannot home hand: connection mode is tactile only"};
  }
  clear_recorded_issues();
  if (Status settled = wait_settled("home hand", epoch); !settled.ok()) {
    return settled;
  }
  if (Status ready = check_start("home hand"); !ready.ok()) {
    return ready;
  }
  homing_state_.store(HomingState::InProgress);

  // Homing voids the previous command
  reset_command_to_idle();

  // Control is requested first, without waiting for the drives the sequence enables
  request_control(false);

  log_info(hand_side_, "homing started");
  result_homing_.store(false);
  request_homing_.store(true);
  return {};
}

Status HandCore::stop_control(const char* operation)
{
  stop_pending_.store(true);
  requested_lifecycle_.store(HandLifecycle::Connected);

  // The RT loop faults the hand on a stop it cannot confirm within kStopTimeoutMs
  const long deadline = now_nanoseconds() + kStopWaitNanoseconds;
  while (now_nanoseconds() < deadline) {
    if (lifecycle_.load() == HandLifecycle::Faulted) {
      const std::uint16_t code = fault_cause_.code;
      return {code, std::string("cannot ") + operation + ": " + stop_failure_reason(code)};
    }
    if (!stop_pending_.load() && lifecycle_.load() == HandLifecycle::Connected) {
      return {};
    }
    timespec poll{0, 1000000L};
    nanosleep(&poll, nullptr);
  }
  return {error_code::kInternalError,
          std::string("cannot ") + operation + ": the stop was neither confirmed nor timed out"};
}

Status HandCore::return_to_connected(Status failure)
{
  reset_command_to_idle();
  const Status stopped = stop_control("stop hand");
  if (stopped.ok()) {
    return failure;
  }
  return {stopped.code, failure.message + ", then " + stop_failure_reason(stopped.code)};
}

Status HandCore::clear_actuator_errors()
{
  const std::array<bool, kActuatorCount>& disabled = comms_.disabled_actuators();
  const std::array<bool, kActuatorCount> silent = silent_actuators(read_diagnostics());
  if (std::find(silent.begin(), silent.end(), true) != silent.end()) {
    return {error_code::kNoResponse, "cannot clear fault: actuators not responding (" + actuator_list(silent) + ")"};
  }
  if (actuator_error_list(read_diagnostics(), disabled).empty()) {
    return {};
  }
  request_error_clear_.store(true);
  const long deadline = now_nanoseconds() + kErrorClearTimeoutNanoseconds;
  std::string remaining;
  while (true) {
    timespec poll{0, 1000000L};
    nanosleep(&poll, nullptr);
    if (lifecycle_.load() == HandLifecycle::Faulted) break;
    remaining = actuator_error_list(read_diagnostics(), disabled);
    if (remaining.empty() || now_nanoseconds() >= deadline) break;
  }
  request_error_clear_.store(false);

  if (lifecycle_.load() == HandLifecycle::Faulted) {
    const std::uint16_t code = fault_cause_.code;
    return {code, "cannot clear fault: hand faulted (" + fault_phrase(code) + ")"};
  }
  if (remaining.empty()) {
    return {};
  }

  // What the hand policy lets run() and home() clear on the way may stay, with a warning
  const DiagnosticsSnapshot latest = read_diagnostics();
  std::array<bool, kActuatorCount> skipped = disabled;
  for (std::size_t i = 0; i < kActuatorCount; ++i) {
    if (tolerated_error(actuator_safety_policy_, latest.actuator_health[i].actuator_error_code)) skipped[i] = true;
  }
  const std::string refused = actuator_error_list(latest, skipped);
  if (refused.empty()) {
    log_warn(hand_side_, "actuator errors left, allowed by the actuator safety policy (" + remaining + ")");
    return {};
  }
  for (std::size_t i = 0; i < kActuatorCount; ++i) {
    if (!skipped[i] && latest.actuator_health[i].actuator_error_code != ActuatorErrorCode::None) {
      record_issue(i, ActuatorIssue::ErrorClearFailed);
    }
  }
  return {error_code::kErrorClearFailed, "cannot clear fault: actuator errors not cleared (" + refused + ")"};
}

void HandCore::transition_to(HandLifecycle next)
{
  // The RT loop may store Faulted meanwhile
  HandLifecycle current = lifecycle_.load();
  do {
    if (current == HandLifecycle::Faulted) return;
  } while (!lifecycle_.compare_exchange_weak(current, next));

  switch (next) {
    case HandLifecycle::Connected:
      log_info(hand_side_, "connected\n" + connection_info_text());
      if (rt_cpu_affinity_ >= 0 && realtime_report_.allowed_cpus != std::to_string(rt_cpu_affinity_)) {
        log_warn(hand_side_, "rt_cpu_affinity " + std::to_string(rt_cpu_affinity_) +
                                 " not applied, the control loop runs on CPUs " + realtime_report_.allowed_cpus);
      }
      if (actuator_safety_policy_ == SafetyPolicy::LooseSafe) {
        log_warn(hand_side_, "actuator safety policy loose_safe: actuator errors never stop the hand, "
                             "for development and hardware checks only");
      }
      break;
    case HandLifecycle::Running:
      log_info(hand_side_, "control started");
      break;
    case HandLifecycle::Disconnected:
    case HandLifecycle::Faulted:
      break;
  }
}

std::string HandCore::connection_info_text() const
{
  std::size_t errors = 0;
  for (const ActuatorHealth& actuator : read_diagnostics().actuator_health) {
    if (actuator.actuator_error_code != ActuatorErrorCode::None) ++errors;
  }
  const RealtimeReport& realtime = realtime_report_;

  std::string text = block_title("Connection Info");
  text += block_row("side", hand_side_ == HandSide::Left ? "left" : "right");
  text += block_row("model", to_string(hand_model_));
  text += block_row("interface", interface_name_);
  text += block_row("rate", std::to_string(1000000000L / kPeriodNanoseconds) + " Hz");
  text += block_row("mode", to_string(connection_mode_));
  text += block_row("safety", std::string("actuator ") + to_string(actuator_safety_policy_) + ", tactile " +
                                  to_string(tactile_safety_policy_));
  text += block_row("auto_home", auto_home_ ? "on" : "off");
  text += block_row("scheduler", realtime.fifo_priority > 0 ? "SCHED_FIFO " + std::to_string(realtime.fifo_priority)
                                                            : std::string("SCHED_OTHER"));
  text += block_row("cpu", std::to_string(realtime.running_cpu));
  text += block_row("affinity", realtime.allowed_cpus);
  text += block_row("memory", realtime.memory_locked ? "locked" : "not locked");
  text += block_row("actuators", std::to_string(kActuatorCount));
  text += block_row("disabled", std::to_string(comms_.disabled_actuator_count()));
  text += block_row("errors", std::to_string(errors));
  text += block_row("sdk", kVersionString);
  return text + block_end();
}

HandCore::WaitResult HandCore::wait_observed(HandLifecycle target, long timeout_nanoseconds,
                                             std::uint64_t epoch)
{
  const long deadline = now_nanoseconds() + timeout_nanoseconds;
  while (true) {
    const HandLifecycle observed = lifecycle_.load();
    if (observed == target) return WaitResult::Reached;
    if (observed == HandLifecycle::Faulted) return WaitResult::Faulted;
    if (epoch != kNoInterrupt && requested_interrupt_epoch_.load() != epoch) return WaitResult::Interrupted;
    if (now_nanoseconds() >= deadline) return WaitResult::TimedOut;
    timespec poll{0, 1000000L};
    nanosleep(&poll, nullptr);
  }
}

Status HandCore::wait_first_frame(const char* operation, std::uint64_t epoch)
{
  const long start = now_nanoseconds();
  long next_report = start + kWaitReportNanoseconds;
  while (!check_first_frame_.load()) {
    const long now = now_nanoseconds();
    if (requested_interrupt_epoch_.load() != epoch) {
      return {error_code::kInterrupted,
              std::string("cannot ") + operation + ": interrupted by " + requested_interrupt_by_.load()};
    }
    if (now - start >= kFirstFrameTimeoutNanoseconds) break;
    if (now >= next_report) {
      log_info(hand_side_, "waiting for the hand on " + interface_name_ + " (" +
                               std::to_string((now - start) / kWaitReportNanoseconds) + " s)");
      next_report += kWaitReportNanoseconds;
    }
    timespec poll{0, 1000000L};
    nanosleep(&poll, nullptr);
  }
  if (check_first_frame_.load()) {
    return {};
  }
  const std::string within = " within " + std::to_string(kFirstFrameTimeoutNanoseconds / 1000000000L) + " s";
  const std::uint16_t seen = check_frames_seen_.load();
  if (seen == 0) {
    return {error_code::kNoFirstFrame,
            std::string("cannot ") + operation + ": no data received from " + interface_name_ + within};
  }
  const std::uint16_t needed =
      connection_mode_ == ConnectionMode::TactileOnly ? canfd::kTactileFrameMask : required_frames();
  const auto missing = static_cast<std::uint16_t>(needed & ~seen);
  return {error_code::kNoFirstFrame, std::string("cannot ") + operation + ": no " +
                                         frame_list(missing, hand_side_) + " frames from " + interface_name_ + within};
}

Status HandCore::wait_settled(const char* operation, std::uint64_t epoch)
{
  const long deadline = now_nanoseconds() + kSettleWaitNanoseconds;
  while (!check_settled_.load(std::memory_order_acquire)) {
    if (lifecycle_.load() == HandLifecycle::Faulted) {
      const std::uint16_t code = fault_cause_.code;
      return {code, std::string("cannot ") + operation + ": hand faulted (" + fault_phrase(code) + ")"};
    }
    if (requested_interrupt_epoch_.load() != epoch) {
      return {error_code::kInterrupted,
              std::string("cannot ") + operation + ": interrupted by " + requested_interrupt_by_.load()};
    }
    if (now_nanoseconds() >= deadline) {
      return {error_code::kInternalError, std::string("cannot ") + operation + ": the link did not settle"};
    }
    timespec poll{0, 1000000L};
    nanosleep(&poll, nullptr);
  }
  return {};
}

Status HandCore::check_start(const char* operation)
{
  if (check_other_master_.load(std::memory_order_relaxed)) {
    return {error_code::kOtherMaster,
            std::string("cannot ") + operation + ": another master is commanding this hand on " + interface_name_};
  }

  const DiagnosticsSnapshot latest = read_diagnostics();

  if (connection_mode_ == ConnectionMode::TactileIncluded && tactile_safety_policy_ != SafetyPolicy::LooseSafe) {
    if (const std::uint16_t lost = lost_tactile_frames(latest.comms_health.receive_status); lost != 0) {
      return {error_code::kReceiveLost,
              std::string("cannot ") + operation + ": tactile frames lost (" + frame_list(lost, hand_side_) + ")"};
    }
  }

  const std::array<bool, kActuatorCount> silent = silent_actuators(latest);
  if (std::find(silent.begin(), silent.end(), true) != silent.end()) {
    return {error_code::kNoResponse,
            std::string("cannot ") + operation + ": actuators not responding (" + actuator_list(silent) + ")"};
  }

  std::array<bool, kActuatorCount> skipped = comms_.disabled_actuators();
  for (std::size_t i = 0; i < kActuatorCount; ++i) {
    if (tolerated_error(actuator_safety_policy_, latest.actuator_health[i].actuator_error_code)) skipped[i] = true;
  }
  if (const std::string errors = actuator_error_list(latest, skipped); !errors.empty()) {
    return {error_code::kErrorReported, std::string("cannot ") + operation + ": actuator errors (" + errors + ")"};
  }
  return {};
}

std::uint16_t HandCore::required_frames() const noexcept
{
  std::uint16_t frames = 0;
  if (connection_mode_ != ConnectionMode::TactileOnly) frames |= canfd::kHandFrameMask;
  if (connection_mode_ != ConnectionMode::TactileExcluded && tactile_safety_policy_ != SafetyPolicy::LooseSafe) {
    frames |= canfd::kTactileFrameMask;
  }
  return frames;
}

bool HandCore::required_frames_arrived(std::uint16_t seen) const noexcept
{
  if (connection_mode_ == ConnectionMode::TactileOnly) {
    return (seen & canfd::kTactileFrameMask) != 0;
  }
  const std::uint16_t required = required_frames();
  return (seen & required) == required;
}

void HandCore::record_issue(std::size_t actuator_index, ActuatorIssue issue) noexcept
{
  result_issue_[actuator_index].store(issue, std::memory_order_relaxed);
}

void HandCore::clear_recorded_issues() noexcept
{
  for (std::atomic<ActuatorIssue>& issue : result_issue_) {
    issue.store(ActuatorIssue::None, std::memory_order_relaxed);
  }
}

Status HandCore::log_failure(Status failure)
{
  if (failure.code < kFirstDeviceErrorCode || lifecycle_.load() == HandLifecycle::Faulted) {
    return failure;
  }
  // A call outside a run has no counted errors to list
  std::string record = failure.message;
  if (check_frames_seen_.load() != 0) {
    record += "\n" + diagnostics_text(read_diagnostics(), comms_.disabled_actuators(), {}, hand_side_);
  }
  log_debug(hand_side_, failure.code, record);
  return failure;
}

Status HandCore::finish_call(Status result, const char* operation)
{
  if (result.code != error_code::kInterrupted) {
    return log_failure(result);
  }
  log_info(hand_side_, std::string(operation) + " interrupted by " + requested_interrupt_by_.load());
  return {};
}

// Requesting Disconnected is the loop's exit signal
void HandCore::stop_control_loop()
{
  requested_lifecycle_.store(HandLifecycle::Disconnected);
  if (rt_thread_.joinable()) {
    rt_thread_.join();
  }
}

void HandCore::reset_fault_state()
{
  fault_cause_ = {};
  stop_pending_.store(false);
  request_fault_code_.store(0);
  request_error_clear_.store(false);
  request_homing_.store(false);
  active_homing_.store(false);
  request_hold_.store(false);
  active_hold_.store(false);
}

// ------------------------------ Command write -------------------------------

void HandCore::republish_staged()
{
  std::lock_guard<std::mutex> lock(staging_mutex_);
  command_buffer_.write(staging_command_);
  controller_config_buffer_.write(staging_controller_config_);
}

void HandCore::reset_command_to_idle()
{
  std::lock_guard<std::mutex> lock(staging_mutex_);
  staging_command_.controller = Idle{};
  command_buffer_.write(staging_command_);
}

void HandCore::stage_max_effort(const std::array<double, kActuatorCount>& clamped)
{
  std::lock_guard<std::mutex> lock(staging_mutex_);
  staging_command_.max_effort_pct = clamped;
  command_buffer_.write(staging_command_);
}

void HandCore::set_command_to_home_hold()
{
  ActuatorPositionTarget hold{};
  hold.target.fill(kMinTargetCount);
  std::lock_guard<std::mutex> lock(staging_mutex_);
  staging_command_.controller = hold;
  command_buffer_.write(staging_command_);
  active_hold_.store(true, std::memory_order_relaxed);
}

void HandCore::set_command_to_position_hold(const HandSnapshot& hand_state)
{
  ActuatorPositionTarget hold{};
  for (std::size_t i = 0; i < kActuatorCount; ++i) {
    hold.target[i] = hand_state.actuators.position_count[i];
  }
  std::lock_guard<std::mutex> lock(staging_mutex_);
  staging_command_.controller = hold;
  command_buffer_.write(staging_command_);
  active_hold_.store(true, std::memory_order_relaxed);
}

// --------------------------------- Helpers ----------------------------------

namespace
{

bool workspace_clamp_enabled(HandSide side)
{
  const char* value = std::getenv("AIDIN_HAND2_WORKSPACE_CLAMP");
  if (value == nullptr || std::string(value) != "0") return true;
  log_warn(side, "workspace clamp DISABLED by AIDIN_HAND2_WORKSPACE_CLAMP=0 "
                 "(targets bypass the reachable-workspace limits, limit measurement only)");
  return false;
}

template <class Values>
bool all_finite(const Values& values)
{
  for (const double value : values) if (!std::isfinite(value)) return false;
  return true;
}

std::uint16_t joint_impedance_refusal(const JointImpedanceConfig& config)
{
  for (const double stiffness : config.stiffness) {
    if (!std::isfinite(stiffness) || stiffness < 0.0 || stiffness > 1.0) return error_code::kImpedanceStiffnessInvalid;
  }
  if (!std::isfinite(config.cutoff_freq) || config.cutoff_freq < 0.0) return error_code::kImpedanceCutoffInvalid;
  return 0;
}

bool is_command_valid(const JointPositionCommand& command)
{
  return all_finite(command.target);
}

bool is_command_valid(const JointImpedanceCommand& command)
{
  return all_finite(command.target);
}

bool is_command_valid(const ActuatorPositionCommand& command)
{
  constexpr double kMin = static_cast<double>(std::numeric_limits<std::int32_t>::min());
  constexpr double kMax = static_cast<double>(std::numeric_limits<std::int32_t>::max());
  if (!all_finite(command.target)) return false;
  for (const double target : command.target) if (target < kMin || target > kMax) return false;
  return true;
}

bool is_command_valid(const ActuatorEffortCommand& command)
{
  return all_finite(command.target);
}


bool frame_missing(CommsStatus status, bool settled)
{
  return status == CommsStatus::Lost || (settled && status == CommsStatus::Inactive);
}

bool tolerated_error(SafetyPolicy policy, ActuatorErrorCode code)
{
  if (policy == SafetyPolicy::LooseSafe) return true;
  return policy == SafetyPolicy::Safe && code == ActuatorErrorCode::UnderVoltageError;
}

std::uint16_t lost_tactile_frames(const std::array<CommsStatus, kFrameCapacity>& receive)
{
  // canfd::StateFrame order from Thumb
  std::uint16_t lost = 0;
  for (auto frame = static_cast<std::size_t>(canfd::StateFrame::Thumb); frame < canfd::kStateFrameCount; ++frame) {
    if (receive[frame] == CommsStatus::Lost) lost |= static_cast<std::uint16_t>(1U << frame);
  }
  return lost;
}

std::array<bool, kActuatorCount> silent_actuators(const DiagnosticsSnapshot& diagnostics)
{
  std::array<bool, kActuatorCount> silent{};
  for (std::size_t i = 0; i < kActuatorCount; ++i) {
    silent[i] = diagnostics.actuator_health[i].issue == ActuatorIssue::NoResponse;
  }
  return silent;
}

}  // namespace

}  // namespace aidin_hand2
