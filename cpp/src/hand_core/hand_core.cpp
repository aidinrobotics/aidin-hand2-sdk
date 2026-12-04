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
#include "types/public_conversion.hpp"

// HandCore is split by the thread that runs the code
//   hand_core.cpp                               the user thread
//   threads/hand_core_control_thread.cpp        the RT thread
//   threads/hand_core_event_logging_thread.cpp  the event logging thread

namespace aidin_hand2
{

namespace
{

// Percent of rated current, 1000 = 100%
constexpr double kDefaultMaxEffort = 1000.0;
constexpr double kMaxEffortLimit   = 2000.0;

// The same budget the homing enable stage uses, because it is the same drive handshake
constexpr long kEnableTimeoutNanoseconds = 4000000000L;

// Above the RT loop's 1 s stop timeout, which faults the hand before this runs out
constexpr long kStopWaitNanoseconds = 2000000000L;

// How long clear_fault() gives the fault reset
constexpr long kErrorClearTimeoutNanoseconds = 1000000000L;

// The master board starts sending about 8 s after power-up, so a connect() right after it still
// finds the hand, and the wait logs once a second
constexpr long kFirstFrameTimeoutNanoseconds = 10000000000L;
constexpr long kWaitReportNanoseconds = 1000000000L;

// Above the RT loop's 1 s settle time, which follows the first frames
constexpr long kSettleWaitNanoseconds = 2000000000L;

// A wait_observed() epoch that no interrupt() reaches
constexpr std::uint64_t kNoInterrupt = std::numeric_limits<std::uint64_t>::max();

// From 3xx up a call fails on the CAN side, the hand or the SDK itself, below that on the caller's
// arguments or call order
constexpr std::uint16_t kFirstDeviceErrorCode = 300;

// Off only under AIDIN_HAND2_WORKSPACE_CLAMP=0, for measuring the reachable limits
bool workspace_clamp_enabled(HandSide side);

// A non-finite target would reach a static_cast below, which is undefined behaviour
template <class Values>
bool all_finite(const Values& values);

// E109 when an array has another length than the hand model's, what naming it in the message
Status check_length(std::size_t size, std::size_t expected, const char* what);

// Joint stiffness in [0, 1] and cutoff_freq >= 0, all finite
Status check_joint_impedance(const JointImpedanceConfig& config);

bool is_command_valid(const JointPositionCommand& command);
bool is_command_valid(const JointImpedanceCommand& command);
bool is_command_valid(const ActuatorPositionCommand& command);
bool is_command_valid(const ActuatorEffortCommand& command);

// Drops the command without throwing, and logs once on the accept to reject change so 500 Hz
// cannot flood the log
Status drop_invalid_command(HandSide side, std::atomic<std::uint64_t>& count,
                            std::atomic<bool>& rejection_active);

// -1 = lost, and 0 = never arrived counts once the settle time has passed
bool frame_missing(float interval_ms, bool settled);

// The actuator errors a hand policy lets run() and home() clear on the way, and lets clear_fault()
// leave behind
bool tolerated_error(SafetyPolicy policy, ActuatorErrorCode code);

// Tactile frames link_health shows as lost, bit i being canfd::StateFrame i
std::uint16_t lost_tactile_frames(const std::array<float, kFrameCapacity>& link);

// Actuators diagnostics marks NoResponse
std::array<bool, kActuatorCount> silent_actuators(const DiagnosticsSnapshot& diagnostics);

}  // namespace

// ------------------------------- Construction -------------------------------

HandCore::HandCore(const HandConfig& config)
: HandCore(config, composition_of(config.hand_model))
{
}

HandCore::HandCore(const HandConfig& config, const ModelComposition& composition)
: comms_(config, composition.description.actuator_count),
  rt_cpu_affinity_(config.rt_cpu_affinity),
  auto_home_(config.auto_home),
  workspace_clamp_(workspace_clamp_enabled(config.hand_side)),
  connection_mode_(config.connection_mode),
  hand_safety_policy_(config.hand_safety_policy),
  tactile_safety_policy_(config.tactile_safety_policy),
  interface_name_(config.interface_name),
  hand_side_(config.hand_side),
  hand_model_(config.hand_model),
  solver_(composition.solver),
  actuator_(composition.actuator),
  description_(composition.description),
  joint_position_controller_(kPeriodNanoseconds, composition.solver),
  joint_impedance_controller_(kPeriodNanoseconds, composition.solver, composition.hard_stiffness,
                              composition.actuator)
{
  // Seed the buffer so the RT first cycle reads Idle at the default effort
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
    log_info(hand_side_, "connect() ignored, already connected");
    return {};
  }
  if (Status opened = open_link("connect hand"); !opened.ok()) {
    return log_failure(opened);
  }
  transition_to(HandLifecycle::Connected);
  return {};
}

Status HandCore::disconnect()
{
  interrupt("disconnect()");
  std::lock_guard<std::mutex> lock(transition_mutex_);
  if (Status allowed = check_allowed(HandAction::Disconnect); !allowed.ok()) {
    return allowed;
  }
  if (lifecycle_.load() == HandLifecycle::Disconnected) {
    log_info(hand_side_, "disconnect() ignored, already disconnected");
    return {};
  }

  // set_command() only lands in Running, so leaving it voids what was staged. Clearing on the way
  // out spares every way back in its own reset, and holds even if the stop below is not confirmed
  reset_command_to_idle();

  // The drives hold the last command when the link drops, so a running hand stops first
  // An unconfirmed stop still closes, and the failure tells the caller. Faulted only closes
  Status stopped{};
  const HandLifecycle observed = lifecycle_.load();
  if (observed != HandLifecycle::Faulted && (observed == HandLifecycle::Running || stop_pending_.load())) {
    stopped = stop_control("disconnect hand");
  }
  close_link();
  if (!stopped.ok()) {
    return log_failure(stopped);
  }
  log_info(hand_side_, "disconnect() succeeded");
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

  // Reopen without a stop confirmation: the hand was stopped when it faulted
  // The command staged before the fault is voided, as on disconnect()
  if (faulted) {
    log_info(hand_side_, "clearing fault (was E" + std::to_string(previous_code) + ")");
    reset_command_to_idle();
    close_link();
    Status opened = open_link("clear fault");
    if (opened.ok()) opened = wait_settled("clear fault", epoch);
    if (!opened.ok()) {
      close_link();
      // Recorded before Faulted, since no loop is left to write the fault record
      (void)log_failure(opened);
      fault_cause_ = {opened.code, 0, 0};
      lifecycle_.store(HandLifecycle::Faulted, std::memory_order_release);
      log_critical(hand_side_, opened.code, "fault clear failed: " + opened.message);
      return opened;
    }
  } else if (Status settled = wait_settled("clear fault", epoch); !settled.ok()) {
    return log_failure(settled);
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
                               : std::string("clear_fault() succeeded, no actuator error"));
  return {};
}

void HandCore::close()
{
  if (request_destroy_.exchange(true)) {
    return;
  }
  interrupt("destroy()");
  std::lock_guard<std::mutex> lock(transition_mutex_);

  // The drives hold the last command when the link drops, so a running hand stops first
  // A faulted hand is not sent anything, and its fault was logged when it happened
  const HandLifecycle observed = lifecycle_.load();
  if (observed != HandLifecycle::Faulted && (observed == HandLifecycle::Running || stop_pending_.load())) {
    if (Status stopped = stop_control("stop hand"); !stopped.ok()) {
      // destroy() has no caller to throw to
      log_critical(hand_side_, stopped.code, stopped.message);
    }
  }
  stop_control_loop();

  // After the RT thread has ended, so the logging thread can drain what is left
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
  // auto_home makes run() home first, and home() completes enable, homing and Running on its own
  // Without it the hand runs unhomed, and set_command stays refused until home() succeeds
  if (auto_home_ && homing_state_.load() != HomingState::Succeeded) {
    return log_failure(home_locked());
  }
  if (requested_lifecycle_.load() == HandLifecycle::Running &&
      lifecycle_.load() == HandLifecycle::Running) {
    log_info(hand_side_, "run() ignored, already running");
    return {};
  }
  return log_failure(enable_control());
}

Status HandCore::stop()
{
  // The request goes in before the lock, so a run() or home() on another thread stops at once
  if (requested_lifecycle_.load() == HandLifecycle::Running) {
    stop_pending_.store(true);
    requested_lifecycle_.store(HandLifecycle::Connected);
  }
  interrupt("stop()");
  std::lock_guard<std::mutex> lock(transition_mutex_);
  if (Status allowed = check_allowed(HandAction::Stop); !allowed.ok()) {
    return allowed;
  }
  // Only a confirmed stop is a no-op, so a stop still pending is waited for again
  if (lifecycle_.load() == HandLifecycle::Connected && !stop_pending_.load()) {
    log_info(hand_side_, "stop() ignored, already stopped");
    return {};
  }
  reset_command_to_idle();
  if (Status stopped = stop_control("stop hand"); !stopped.ok()) {
    return log_failure(stopped);
  }
  log_info(hand_side_, "stop() succeeded, control stopped");
  return {};
}

Status HandCore::home()
{
  std::lock_guard<std::mutex> lock(transition_mutex_);
  return log_failure(home_locked());
}

Status HandCore::start_homing()
{
  std::lock_guard<std::mutex> lock(transition_mutex_);
  return log_failure(start_homing_locked(requested_interrupt_epoch_.load()));
}

bool HandCore::is_homing() const
{
  return request_homing_.load() || active_homing_.load();
}

// --------------------------------- Command ----------------------------------

Status HandCore::set_command(const Idle& command)
{
  if (Status allowed = check_allowed(HandAction::SetCommand, false); !allowed.ok()) return allowed;
  std::lock_guard<std::mutex> lock(staging_mutex_);
  staging_command_.controller = command;
  command_buffer_.write(staging_command_);
  active_hold_.store(false);
  return {};
}

// The length goes first, so that a wrong one is reported in any lifecycle and is never counted as
// rejected. The checks and the conversion work on fixed-size copies, so a call allocates nothing

Status HandCore::set_command(const JointPositionCommand& command)
{
  const std::size_t expected = description_.active_joint_count;
  if (Status length = check_length(command.target.size(), expected, "cannot set command: target"); !length.ok()) {
    return length;
  }
  if (Status allowed = check_allowed(HandAction::SetCommand); !allowed.ok()) return allowed;
  if (!is_command_valid(command)) {
    return drop_invalid_command(hand_side_, count_rejected_command_, last_command_was_rejected_);
  }
  last_command_was_rejected_.store(false, std::memory_order_relaxed);

  // Pull the target into the reachable workspace before storing
  JointPositionTarget target = to_target(command);
  if (workspace_clamp_) clamp_active_joint_targets(target.target);
  std::lock_guard<std::mutex> lock(staging_mutex_);
  staging_command_.controller = target;
  command_buffer_.write(staging_command_);
  active_hold_.store(false);
  return {};
}

Status HandCore::set_command(const JointImpedanceCommand& command)
{
  const std::size_t expected = description_.active_joint_count;
  if (Status length = check_length(command.target.size(), expected, "cannot set command: target"); !length.ok()) {
    return length;
  }
  if (Status allowed = check_allowed(HandAction::SetCommand); !allowed.ok()) return allowed;
  if (!is_command_valid(command)) {
    return drop_invalid_command(hand_side_, count_rejected_command_, last_command_was_rejected_);
  }
  last_command_was_rejected_.store(false, std::memory_order_relaxed);

  JointImpedanceTarget target = to_target(command);
  if (workspace_clamp_) clamp_active_joint_targets(target.target);
  std::lock_guard<std::mutex> lock(staging_mutex_);
  staging_command_.controller = target;
  command_buffer_.write(staging_command_);
  active_hold_.store(false);
  return {};
}

Status HandCore::set_command(const ActuatorPositionCommand& command)
{
  const std::size_t expected = description_.actuator_count;
  if (Status length = check_length(command.target.size(), expected, "cannot set command: target"); !length.ok()) {
    return length;
  }
  if (Status allowed = check_allowed(HandAction::SetCommand); !allowed.ok()) return allowed;
  if (!is_command_valid(command)) {
    return drop_invalid_command(hand_side_, count_rejected_command_, last_command_was_rejected_);
  }
  last_command_was_rejected_.store(false, std::memory_order_relaxed);
  // Only a caller's target is raised: the SDK's own hold before homing has no hard stop to keep off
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
  if (Status length = check_length(command.target.size(), expected, "cannot set command: target"); !length.ok()) {
    return length;
  }
  if (Status allowed = check_allowed(HandAction::SetCommand); !allowed.ok()) return allowed;
  if (!is_command_valid(command)) {
    return drop_invalid_command(hand_side_, count_rejected_command_, last_command_was_rejected_);
  }
  last_command_was_rejected_.store(false, std::memory_order_relaxed);
  std::lock_guard<std::mutex> lock(staging_mutex_);
  staging_command_.controller = to_target(command);
  command_buffer_.write(staging_command_);
  active_hold_.store(false);
  return {};
}

// ---------------------------------- Config ----------------------------------

Status HandCore::set_max_effort(const std::vector<double>& limit)
{
  if (request_destroy_.load()) {
    return hand_destroyed();
  }
  const std::size_t expected = description_.actuator_count;
  if (Status length = check_length(limit.size(), expected, "cannot set max effort: limit"); !length.ok()) {
    return length;
  }
  if (!all_finite(limit)) {
    return {error_code::kMaxEffortInvalid, "cannot set max effort: limit contains NaN/Inf"};
  }

  // Bound here so everything downstream only ever sees [0, kMaxEffortLimit]
  std::array<double, kActuatorCount> clamped{};
  for (std::size_t i = 0; i < expected && i < clamped.size(); ++i) {
    clamped[i] = std::clamp(limit[i], 0.0, kMaxEffortLimit);
  }
  std::lock_guard<std::mutex> lock(staging_mutex_);
  staging_command_.max_effort_pct = clamped;
  command_buffer_.write(staging_command_);
  return {};
}

Status HandCore::set_controller_config(const JointPositionConfig& config)
{
  if (request_destroy_.load()) {
    return hand_destroyed();
  }
  if (!std::isfinite(config.cutoff_freq) || config.cutoff_freq < 0.0 ||
      !std::isfinite(config.deadband) || config.deadband < 0.0) {
    return {error_code::kJointPositionConfigInvalid,
            "cannot set controller config: joint position cutoff_freq and deadband must be finite and >= 0"};
  }
  std::lock_guard<std::mutex> lock(staging_mutex_);
  staging_controller_config_.joint_position = config;
  controller_config_buffer_.write(staging_controller_config_);
  return {};
}

Status HandCore::set_controller_config(const JointImpedanceConfig& config)
{
  if (request_destroy_.load()) {
    return hand_destroyed();
  }
  const std::size_t expected = description_.active_joint_count;
  if (Status length = check_length(config.stiffness.size(), expected, "cannot set controller config: stiffness");
      !length.ok()) {
    return length;
  }
  if (Status joint = check_joint_impedance(config); !joint.ok()) return joint;
  std::lock_guard<std::mutex> lock(staging_mutex_);
  staging_controller_config_.joint_impedance = to_settings(config);
  controller_config_buffer_.write(staging_controller_config_);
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
  return request_tactile_bias(TactileBiasRequest::Set, HandAction::SetTactileBias);
}

Status HandCore::reset_tactile_bias()
{
  return request_tactile_bias(TactileBiasRequest::Reset, HandAction::ResetTactileBias);
}

// ------------------------------- Observation --------------------------------

HandState HandCore::state() const
{
  HandState out(description_);
  state(out);
  return out;
}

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

Diagnostics HandCore::diagnostics() const
{
  Diagnostics out(description_);
  diagnostics(out);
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
  // Loaded first, so fault_cause_ is read only after Faulted has been seen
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

  // canfd::StateFrame order, the hand frames before Thumb and the tactile frames from it
  const auto& link = diagnostics.link_health;
  const auto first_tactile = static_cast<std::size_t>(canfd::StateFrame::Thumb);
  bool warn = false;

  if (context.connection_mode != ConnectionMode::TactileOnly) {
    for (std::size_t frame = 0; frame < first_tactile; ++frame) {
      if (frame_missing(link[frame], context.settled)) return Alert::Error;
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

  if (context.connection_mode != ConnectionMode::HandOnly) {
    for (std::size_t frame = first_tactile; frame < canfd::kStateFrameCount; ++frame) {
      if (frame_missing(link[frame], context.settled)) warn = true;
    }
  }

  if (diagnostics.loop_health.period_ms >= kSlowLoopPeriodMs) warn = true;
  return warn ? Alert::Warn : Alert::None;
}

// ----------------------------- State transition -----------------------------

// Load the observed value first, so fault_cause_ is read only after Faulted has been seen
Status HandCore::check_allowed(HandAction action, bool require_homed) const
{
  const HandLifecycle observed = lifecycle_.load();
  const HandLifecycle requested = requested_lifecycle_.load();
  const bool homed = require_homed ? homing_state_.load() == HomingState::Succeeded : true;
  const std::uint16_t fault_code = observed == HandLifecycle::Faulted ? fault_cause_.code : 0;
  Status allowed = check_action_allowed(action, requested, observed, request_destroy_.load(), fault_code, homed);

  // The refusal of a fault actuators caused names them, as its log does
  const ActuatorIssue marked = allowed.code == error_code::kErrorLimitReached ? ActuatorIssue::ErrorLimitReached
                               : allowed.code == error_code::kErrorClearFailed ? ActuatorIssue::ErrorClearFailed
                                                                               : ActuatorIssue::None;
  if (marked != ActuatorIssue::None && !allowed.message.empty() && allowed.message.back() == ')') {
    const DiagnosticsSnapshot latest = read_diagnostics();
    std::string list;
    for (std::size_t i = 0; i < kActuatorCount; ++i) {
      const ActuatorHealth& actuator = latest.actuator_health[i];
      if (actuator.issue != marked) continue;
      if (!list.empty()) list += ", ";
      list += std::to_string(i) + " " +
              (actuator.actuator_error_code == ActuatorErrorCode::None ? "EnableLost" : to_string(actuator.actuator_error_code));
    }
    if (!list.empty()) allowed.message.insert(allowed.message.size() - 1, ": " + list);
  }
  return allowed;
}

Status HandCore::open_link(const char* operation)
{
  const std::uint64_t epoch = requested_interrupt_epoch_.load();

  // Cleared first, so a failure to open shows no frames from an earlier link
  check_frames_seen_.store(0);

  // The CAN layer names the interface and the failure, so the call goes in front here
  const Status activated = comms_.activate();
  if (!activated.ok()) {
    return {activated.code, std::string("cannot ") + operation + ": " + activated.message};
  }

  // "auto" may have resolved to a real channel
  interface_name_ = comms_.interface_name();

  check_first_frame_.store(false);
  check_settled_.store(false);
  reset_fault_state();
  clear_recorded_issues();

  // A new link may mean a rebooted drive
  homing_state_.store(HomingState::NotRun);

  republish_staged();

  // Signals the app left at their default now quick stop the hand before they act, and the
  // threads started here leave them to the app's threads
  guard_default_signals();
  const sigset_t app_signal_mask = block_guarded_signals();

  // The RT loop only stays alive while the request is not Disconnected, so set it before the start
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

  // Succeed only once observation has started, so state() never returns a blank snapshot
  if (const Status observed = wait_first_frame(operation, epoch); !observed.ok()) {
    close_link();
    return observed;
  }
  return {};
}

// The loop has ended once stop_control_loop() returns, so lifecycle_ is the user thread's to write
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
  // Idle first, so the worst case is torque-free until the RT loop fills the hold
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
  // An actuator with an error is left to the fault reset, so only the error-free ones timed out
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

// Right after connect() this waits up to the settle time, the only wait in start_homing()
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

  // Homing moves the hand, so the previous command is void
  reset_command_to_idle();

  // Homing is active motion, so control has to be requested first. The sequence enables the
  // drives itself, so this does not wait for them
  request_control(false);

  // comms_ belongs to the RT thread, so the sequence is requested rather than called here
  log_info(hand_side_, "homing started");
  result_homing_.store(false);
  request_homing_.store(true);
  return {};
}

Status HandCore::stop_control(const char* operation)
{
  stop_pending_.store(true);
  requested_lifecycle_.store(HandLifecycle::Connected);

  // The RT loop faults the hand on a stop it cannot confirm in time, so this wait always ends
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
  // The Faulted the unconfirmed stop led to is what the hand is in now, so its number wins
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
    if (tolerated_error(hand_safety_policy_, latest.actuator_health[i].actuator_error_code)) skipped[i] = true;
  }
  const std::string refused = actuator_error_list(latest, skipped);
  if (refused.empty()) {
    log_warn(hand_side_, "actuator errors left, allowed by the hand safety policy (" + remaining + ")");
    return {};
  }
  for (std::size_t i = 0; i < kActuatorCount; ++i) {
    if (!skipped[i] && latest.actuator_health[i].actuator_error_code != ActuatorErrorCode::None) {
      record_issue(i, ActuatorIssue::ErrorClearFailed);
    }
  }
  return {error_code::kErrorClearFailed, "cannot clear fault: actuator errors not cleared (" + refused + ")"};
}

// Pairs a confirmed transition with its "<api>() succeeded" log
// stop() logs after its own confirmation, and Faulted is logged from the event ring
void HandCore::transition_to(HandLifecycle next)
{
  // The RT loop may have stored Faulted meanwhile, and a fault is never overwritten
  HandLifecycle current = lifecycle_.load();
  do {
    if (current == HandLifecycle::Faulted) return;
  } while (!lifecycle_.compare_exchange_weak(current, next));

  switch (next) {
    case HandLifecycle::Connected:
      log_info(hand_side_, "connect() succeeded\n" + connection_info_text());
      if (hand_safety_policy_ == SafetyPolicy::LooseSafe) {
        log_warn(hand_side_, "hand safety policy loose_safe: actuator errors never stop the hand, "
                             "for development and hardware checks only");
      }
      break;
    case HandLifecycle::Running:
      log_info(hand_side_, "run() succeeded, control active");
      break;
    case HandLifecycle::Disconnected:
    case HandLifecycle::Faulted:
      break;
  }
}

// A Connection Info block between two rules, under the succeeded line and from the first column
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
  text += block_row("safety", std::string("hand ") + to_string(hand_safety_policy_) + ", tactile " +
                                  to_string(tactile_safety_policy_));
  text += block_row("auto_home", auto_home_ ? "on" : "off");
  text += block_row("scheduler", realtime.fifo_priority > 0 ? "SCHED_FIFO " + std::to_string(realtime.fifo_priority)
                                                            : std::string("SCHED_OTHER"));
  text += block_row("cpu", std::to_string(realtime.running_cpu));
  text += block_row("affinity", rt_cpu_affinity_ >= 0 ? std::to_string(rt_cpu_affinity_) : std::string("none"));
  text += block_row("memory", realtime.memory_locked ? "locked" : "not locked");
  text += block_row("actuators", std::to_string(kActuatorCount));
  text += block_row("disabled", std::to_string(comms_.disabled_actuator_count()));
  text += block_row("errors", std::to_string(errors));
  text += block_row("sdk", kVersionString);
  return text + block_end();
}

// A fault ends the wait early, because the loop will not reach the target after one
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

// The drives send state frames without being enabled, so silence means the hand is not responding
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
  return {error_code::kNoFirstFrame, std::string("cannot ") + operation + ": no " + frame_list(missing) +
                                         " frames from " + interface_name_ + within};
}

// connect() returns at the first frames, and what is still empty is known only a second later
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
  const DiagnosticsSnapshot latest = read_diagnostics();

  if (connection_mode_ == ConnectionMode::HandAndTactile && tactile_safety_policy_ != SafetyPolicy::LooseSafe) {
    if (const std::uint16_t lost = lost_tactile_frames(latest.link_health); lost != 0) {
      return {error_code::kReceiveLost,
              std::string("cannot ") + operation + ": tactile frames lost (" + frame_list(lost) + ")"};
    }
  }

  const std::array<bool, kActuatorCount> silent = silent_actuators(latest);
  if (std::find(silent.begin(), silent.end(), true) != silent.end()) {
    return {error_code::kNoResponse,
            std::string("cannot ") + operation + ": actuators not responding (" + actuator_list(silent) + ")"};
  }

  std::array<bool, kActuatorCount> skipped = comms_.disabled_actuators();
  for (std::size_t i = 0; i < kActuatorCount; ++i) {
    if (tolerated_error(hand_safety_policy_, latest.actuator_health[i].actuator_error_code)) skipped[i] = true;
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
  if (connection_mode_ != ConnectionMode::HandOnly && tactile_safety_policy_ != SafetyPolicy::LooseSafe) {
    frames |= canfd::kTactileFrameMask;
  }
  return frames;
}

// TactileOnly is for reading what the sensors give, so one tactile frame is proof enough of the hand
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

// The first line is the message the exception carries, so the file holds what the caller was told
Status HandCore::log_failure(Status failure)
{
  if (failure.code < kFirstDeviceErrorCode || lifecycle_.load() == HandLifecycle::Faulted) {
    return failure;
  }
  // A call outside a run has no counted errors to list
  std::string record = failure.message;
  if (check_frames_seen_.load() != 0) {
    record += "\n" + diagnostics_text(read_diagnostics(), comms_.disabled_actuators(), {});
  }
  log_debug(hand_side_, failure.code, record);
  return failure;
}

// Requesting Disconnected is the loop's exit signal
void HandCore::stop_control_loop()
{
  requested_lifecycle_.store(HandLifecycle::Disconnected);
  if (rt_thread_.joinable()) {
    rt_thread_.join();
  }
}

// The RT loop logs the cycle it takes the request in, so nothing is logged here
Status HandCore::request_tactile_bias(TactileBiasRequest request, HandAction action)
{
  if (Status allowed = check_allowed(action); !allowed.ok()) return allowed;
  request_tactile_bias_.store(request);
  return {};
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

// A RealtimeBuffer hands over a value once, and the loop that consumed the last one is gone with
// its thread. A newly started loop begins from a default HandCommand, whose effort cap is 0, and
// from a default ControllerConfig, so connect() puts the staged state back on the wire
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

// The hand backs out of the push pose to kMinTargetCount and holds there, off the stop at count 0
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

Status check_length(std::size_t size, std::size_t expected, const char* what)
{
  if (size == expected) return {};
  return {error_code::kArrayLengthInvalid,
          std::string(what) + " has " + std::to_string(size) + " values, expected " + std::to_string(expected)};
}

Status check_joint_impedance(const JointImpedanceConfig& config)
{
  const auto fail = [](std::uint16_t code, const char* what) {
    return Status{code, std::string("cannot set controller config: joint impedance ") + what};
  };
  for (const double stiffness : config.stiffness) {
    if (!std::isfinite(stiffness) || stiffness < 0.0 || stiffness > 1.0) {
      return fail(error_code::kImpedanceStiffnessInvalid, "stiffness must be finite and in [0, 1]");
    }
  }
  if (!std::isfinite(config.cutoff_freq) || config.cutoff_freq < 0.0) {
    return fail(error_code::kImpedanceCutoffInvalid, "cutoff_freq must be finite and >= 0");
  }
  return {};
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

Status drop_invalid_command(HandSide side, std::atomic<std::uint64_t>& count,
                            std::atomic<bool>& rejection_active)
{
  count.fetch_add(1, std::memory_order_relaxed);
  if (!rejection_active.exchange(true)) {
    log_warn(side, "set_command: command with an invalid value dropped, previous command kept");
  }
  return {};
}

bool frame_missing(float interval_ms, bool settled)
{
  return interval_ms < 0.0f || (settled && interval_ms == 0.0f);
}

bool tolerated_error(SafetyPolicy policy, ActuatorErrorCode code)
{
  if (policy == SafetyPolicy::LooseSafe) return true;
  return policy == SafetyPolicy::Safe && code == ActuatorErrorCode::UnderVoltageError;
}

std::uint16_t lost_tactile_frames(const std::array<float, kFrameCapacity>& link)
{
  // canfd::StateFrame order from Thumb
  std::uint16_t lost = 0;
  for (auto frame = static_cast<std::size_t>(canfd::StateFrame::Thumb); frame < canfd::kStateFrameCount; ++frame) {
    if (link[frame] < 0.0F) lost |= static_cast<std::uint16_t>(1U << frame);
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
