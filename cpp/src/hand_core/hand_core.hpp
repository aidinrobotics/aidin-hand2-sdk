#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <aidin_hand2/types/command.hpp>
#include <aidin_hand2/types/config.hpp>
#include <aidin_hand2/types/diagnostics.hpp>
#include <aidin_hand2/types/description.hpp>
#include <aidin_hand2/types/state.hpp>

#include "hand_core/comms/hand_comms.hpp"
#include "hand_core/controllers/joint_impedance_controller.hpp"
#include "hand_core/controllers/joint_position_controller.hpp"
#include "hand_core/kinematics/kinematics.hpp"
#include "hand_core/lifecycle/action_check.hpp"
#include "hand_core/util/exit_guard.hpp"
#include "hand_core/util/realtime_setup.hpp"
#include "types/actuator_constants.hpp"
#include "types/actuator_status.hpp"
#include "types/hand_command.hpp"
#include "types/hand_snapshot.hpp"
#include "types/realtime_buffer.hpp"
#include "types/realtime_event_ring.hpp"
#include "types/status.hpp"

namespace aidin_hand2
{

namespace test { struct HandCoreTestPeer; }

struct ModelComposition;

// One hand's HandComms, RT control thread and state buffers, owned by HandManager
// Three threads that never call each other, they meet only on the channels drawn below
//
//   user thread                          RT control thread        event logging thread
//   -----------                          -----------------        --------------------
//   set_command ----------> command_buffer_ ----------->
//   set_controller_config -> controller_config_buffer_ ->
//   home ------------------> request_homing_ ----------->
//                         <- result_homing_ <------------
//   tactile bias ---------> request_tactile_bias_ ------>
//                         <- tactile_bias_buffer_ <------
//   connect/run/stop ------> requested_lifecycle_ ------->
//   stop/disconnect -------> stop_pending_ -------------->
//   clear_fault -----------> request_error_clear_ ------->
//   exit handlers ---------> exit_slot_ ----------------->
//                         <- lifecycle_ <----------------
//   state                 <- state_buffer_ <-------------
//   diagnostics           <- diagnostics_buffer_ <-------
//                                          event_ring_ -------------> log text
//                                          fault_diagnostics_buffer_ -> fault record
//
// The RT loop runs from connect or clear_fault until disconnect, destroy or Faulted
// comms_ belongs to the RT thread while the loop runs
//
// requested_lifecycle_ is what a call asked for
// lifecycle_ is what the hand was observed to reach
// While the loop runs only the RT thread writes lifecycle_
class HandCore {
  friend struct test::HandCoreTestPeer;

 public:
  // ------------------------------ Construction ------------------------------

  explicit HandCore(const HandConfig& config);
  ~HandCore();

  HandCore(const HandCore&) = delete;
  HandCore& operator=(const HandCore&) = delete;
  HandCore(HandCore&&) = delete;
  HandCore& operator=(HandCore&&) = delete;

  // ------------------------------- Connection -------------------------------

  // Open the CAN socket and start the read-only control loop (blocking)
  [[nodiscard]] Status connect();

  // Stop the actuators if needed, end the control loop and close the CAN socket (blocking)
  [[nodiscard]] Status disconnect();

  // Clear the actuator errors back to Connected, reopening first from Faulted (blocking)
  [[nodiscard]] Status clear_fault();

  // Disconnect and refuse every later call (blocking)
  void close();

  // ------------------------------- Operation --------------------------------

  // Enable the drives holding where they are, and wait for them to confirm it (blocking)
  [[nodiscard]] Status run();

  // Quick stop the drives and return to Connected (blocking)
  [[nodiscard]] Status stop();

  // Hard stop homing (blocking)
  [[nodiscard]] Status home();

  // True while a homing sequence is running
  [[nodiscard]] bool is_homing() const;

  // -------------------------------- Command ---------------------------------

  // A refused set_*() call returns its code with no message, refuse() logging the message

  [[nodiscard]] Status set_command(const Idle& command);
  [[nodiscard]] Status set_command(const JointPositionCommand& command);
  [[nodiscard]] Status set_command(const JointImpedanceCommand& command);
  [[nodiscard]] Status set_command(const ActuatorPositionCommand& command);
  [[nodiscard]] Status set_command(const ActuatorEffortCommand& command);

  // --------------------------------- Config ---------------------------------

  [[nodiscard]] Status set_max_effort(double limit);
  [[nodiscard]] Status set_max_effort(const std::vector<double>& limit);
  [[nodiscard]] Status set_controller_config(const JointPositionConfig& config);
  [[nodiscard]] Status set_controller_config(const JointImpedanceConfig& config);

  // Applies from the next joint set_command(), a stored target keeps its clamp
  [[nodiscard]] Status set_workspace_clamp(WorkspaceClamp mode);

  // What the loop takes from the next cycle on, max effort after the clamp
  [[nodiscard]] std::vector<double> max_effort() const;
  [[nodiscard]] JointPositionConfig joint_position_config() const;
  [[nodiscard]] JointImpedanceConfig joint_impedance_config() const;
  [[nodiscard]] WorkspaceClamp workspace_clamp() const noexcept { return workspace_clamp_.load(); }

  // -------------------------------- Tactile ---------------------------------

  // Both take effect from the next cycle (non-blocking)
  [[nodiscard]] Status set_tactile_bias();
  [[nodiscard]] Status reset_tactile_bias();

  // ------------------------------ Observation -------------------------------

  [[nodiscard]] TactileState tactile_bias() const;

  // Into out, reusing its storage when it already has this model's sizes
  void state(HandState& out) const;
  void diagnostics(Diagnostics& out) const;

  [[nodiscard]] const HandDescription& description() const noexcept { return description_; }
  [[nodiscard]] HandInfo hand_info() const;
  [[nodiscard]] CommandMode command_mode() const;
  [[nodiscard]] HandLifecycle lifecycle() const noexcept { return lifecycle_.load(); }
  [[nodiscard]] HandSide hand_side() const noexcept { return hand_side_; }

  // The set_*() calls, whose refusals are logged apart
  enum class SetCall { Command, MaxEffort, ControllerConfig, SetTactileBias, ResetTactileBias, WorkspaceClamp };

 private:
  // What set_tactile_bias() and reset_tactile_bias() ask the RT loop for
  enum class TactileBiasRequest { None, Set, Reset };

  // How a wait for the observed lifecycle ended
  enum class WaitResult { Reached, Faulted, Interrupted, TimedOut };

  // What compute_alert() needs beyond Diagnostics
  struct AlertContext {
    ConnectionMode connection_mode{ConnectionMode::TactileIncluded};

    // HandConfig::disabled_actuators as a mask, these are not read
    std::array<bool, kActuatorCount> disabled{};

    // The settle time after the first frame has passed, before it a frame at 0 is not missing
    bool settled{false};
  };

  // =============================== Functions ================================

  // ------------------------------ Construction ------------------------------

  // The public constructor picks the model's composition once and builds the hand from it
  HandCore(const HandConfig& config, const ModelComposition& composition);

  // ---------------------------- State transition ----------------------------

  [[nodiscard]] Status check_allowed(HandAction action) const;

  // The code check_allowed() refuses with, 0 when allowed, decided without allocating
  [[nodiscard]] std::uint16_t refusal(HandAction action) const noexcept;

  // The message of a refusal, naming the actuators of an E506 or E507 fault
  [[nodiscard]] std::string refusal_message(HandAction action, std::uint16_t code) const;

  // Refuses a set_*() call with code, logging the message only when rejection_logs_ lets it through
  // given and expected are the lengths an E109 names
  [[nodiscard]] Status refuse(SetCall call, std::uint16_t code, std::size_t given = 0, std::size_t expected = 0);

  // Counts the command in rejected_command_count and refuses it with E112
  [[nodiscard]] Status refuse_invalid_command();

  // The message of a refused set_*() call
  [[nodiscard]] std::string rejection_message(SetCall call, std::uint16_t code, std::size_t given,
                                              std::size_t expected) const;

  // Activates comms and starts the threads up to the first frame, with transition_mutex_ held
  // operation is the "<action>" of a "cannot <action>: " message
  [[nodiscard]] Status open_link(const char* operation);

  // Stops the loop and closes the socket without a stop confirmation, then Disconnected
  void close_link();

  // Wakes every wait that read an older epoch, called before taking transition_mutex_
  // by is the request named in the interrupted call's message
  void interrupt(const char* by);

  // Request control without waiting for the drives, hold true to start from the measured pose
  void request_control(bool hold);

  // request_control() plus the wait for the drives to confirm the enable, which run() needs
  [[nodiscard]] Status enable_control();

  // home() with transition_mutex_ held, epoch read when the call began
  // start_homing_locked() waits only for the settle, right after connect()
  [[nodiscard]] Status home_locked();
  [[nodiscard]] Status start_homing_locked(std::uint64_t epoch);

  // Quick stops and waits for Connected, Faulted on an unconfirmed stop
  [[nodiscard]] Status stop_control(const char* operation);

  // Quick stops back to Connected after a failed run() or home(), and passes failure on
  // After an unconfirmed stop the code is that of the Faulted it led to
  [[nodiscard]] Status return_to_connected(Status failure);

  // Fault reset the actuators with an error in Connected and wait for the errors to clear
  [[nodiscard]] Status clear_actuator_errors();

  // Stores a confirmed Connected or Running and logs it
  // It never overwrites an observed Faulted
  void transition_to(HandLifecycle next);

  // The Connection Info block connect() logs under its succeeded line
  [[nodiscard]] std::string connection_info_text() const;

  // Waits for the observed lifecycle to reach target, giving up on Faulted or the timeout
  // An interrupt() after epoch was read ends it too, unless epoch is kNoInterrupt
  WaitResult wait_observed(HandLifecycle target, long timeout_nanoseconds, std::uint64_t epoch);

  // Waits for the frames connect() needs, giving up after kFirstFrameTimeoutNanoseconds
  // An interrupt() after epoch was read ends it too
  [[nodiscard]] Status wait_first_frame(const char* operation, std::uint64_t epoch);

  // Waits for the link to settle, once per link, kSettleMs after the first frames
  [[nodiscard]] Status wait_settled(const char* operation, std::uint64_t epoch);

  // What run() and home() refuse to start on, leaving the state as it was
  // Another master's recent command, lost tactile frames unless LooseSafe, silent actuators,
  // untolerated actuator errors
  [[nodiscard]] Status check_start(const char* operation);

  // The frames connect() waits for
  // In TactileOnly any one tactile frame will do
  [[nodiscard]] std::uint16_t required_frames() const noexcept;
  [[nodiscard]] bool required_frames_arrived(std::uint16_t seen) const noexcept;

  // The issues an event left, cleared when connect(), run(), home() or clear_fault() starts
  void record_issue(std::size_t actuator_index, ActuatorIssue issue) noexcept;
  void clear_recorded_issues() noexcept;

  // Logs a failure from kFirstDeviceErrorCode up as a Debug record, message then diagnostics
  // Only the message when no frame arrived, nothing in Faulted
  [[nodiscard]] Status log_failure(Status failure);

  // A kInterrupted result becomes success with an Info line naming operation, any other goes to log_failure
  [[nodiscard]] Status finish_call(Status result, const char* operation);

  void stop_control_loop();

  // Clear the fault cause and every pending request and active flag
  void reset_fault_state();

  // ----------------------------- Command write ------------------------------

  // Writes the staged command and config again for a new RT loop, which starts from defaults
  void republish_staged();

  void reset_command_to_idle();

  // Values already clamped to [0, kMaxEffortLimit]
  void stage_max_effort(const std::array<double, kActuatorCount>& clamped);

  // Hold every actuator at kMinTargetCount, off the hard stop, right after homing
  void set_command_to_home_hold();

  // Hold the measured pose when run() enables the drives
  void set_command_to_position_hold(const HandSnapshot& hand_state);

  // ------------------------------ Observation -------------------------------

  // diagnostics() without the destroy check, for the SDK's own reads
  [[nodiscard]] DiagnosticsSnapshot read_diagnostics() const;

  // Adds the homing state, the rejected command count and the recorded issues
  // A recorded issue overrides the one the RT loop reports
  void add_recorded_values(DiagnosticsSnapshot& diagnostics) const noexcept;

  // Diagnostics::alert from the rest of Diagnostics, ignoring its alert field
  // The side the connection mode leaves out is not read
  [[nodiscard]] static Alert compute_alert(const DiagnosticsSnapshot& diagnostics, const AlertContext& context);

  // ------------------------ Control loop [RT thread] ------------------------

  // Everything run_control_loop carries from one cycle to the next
  struct LoopState {
    // Last value read, kept when no new one arrives
    HandCommand      active_command{};
    ControllerConfig active_controller_config{};

    // Compared against to find what changed from the previous cycle
    std::array<ActuatorErrorCode, kActuatorCount> previous_error_code{};
    bool          homing_was_active{false};
    HomingPhase   previous_homing_phase{};

    // The cycle the frames connect() waits for had all arrived, and the settle time after it
    bool          first_frame_reported{false};
    std::uint64_t first_frame_cycle{0};
    bool          settled{false};

    // Tactile frames reported lost, bit i = canfd::StateFrame i
    std::uint16_t tactile_lost{0};

    std::uint64_t deadline_misses{0};
    long          previous_cycle_start{0};

    // loop_health.period_ms over kPeriodWindowMs windows, the first one reported as it fills
    double        period_window_ms{0.0};
    long          period_window_cycles{0};
    double        mean_period_ms{0.0};
    bool          period_averaged{false};

    // A closed window's mean at kSlowLoopPeriodMs or above, logged only when it changes
    bool          period_slow{false};

    // What the last cycle published, which the fault record shows once the loop ends in Faulted
    DiagnosticsSnapshot last_diagnostics{};

    // Actuator errors and enable losses counted in this run against kErrorLimit
    // previous_enabled is what an enable loss is judged against
    int                              error_count{0};
    bool                             counting{false};
    std::array<bool, kActuatorCount> previous_enabled{};

    // Per actuator, the cycle by which an error or enable loss has to be gone, 0 = none pending
    std::array<std::uint64_t, kActuatorCount> recovery_deadline{};

    // error_count when the hand faulted in a run, 0 outside one, which the fault record lists
    int fault_counted{0};

    // Cycles spent waiting on the current stop, 0 while none is pending
    long stop_cycles{0};

    // Quick stop cycles still to send after Faulted, 0 = leave the loop
    int fault_quick_stop_cycles{0};
  };

  void run_control_loop();

  // ----------------------- Loop internals [RT thread] -----------------------

  // The only way into Faulted while the loop runs, with the cause stored first
  //   quick_stop  false for a lost link, which leaves the loop without sending anything
  //   mask        the lost frames of E403, the actuators of E506 and E507
  void enter_faulted(LoopState& loop, std::uint16_t code, std::uint64_t cycle, std::int32_t detail,
                     bool quick_stop, std::int32_t mask = 0);

  // FK, updates last_valid_joint_rad_
  void fill_joint_state(HandSnapshot& hand_state);

  // Takes or clears tactile_bias_ on request and logs that cycle, then subtracts it
  void apply_tactile_bias(HandSnapshot& hand_state, std::uint64_t cycle);

  [[nodiscard]] canfd::CommandFrames command_to_frames(
      const HandCommand& command, const ControllerConfig& controller_config,
      const HandSnapshot& hand_state, const ActuatorStatus& actuator_status);

  // Fills HandSnapshot.commanded, NaN target and setpoint unless the source is Command
  static void fill_commanded(CommandedSnapshot& echo, const HandCommand& command,
                             const canfd::CommandFrames& frames, CommandSource source);

  // True while the hand frames still arrive
  // Faults on a lost hand frame, or on a lost tactile frame in Running under StrictSafe
  // 0x124 is lost after status_word_loss_cycles, the other frames after loss_cycles
  [[nodiscard]] bool watch_link(LoopState& loop, std::uint64_t cycle, long loss_cycles, long status_word_loss_cycles);

  // Mirrors whether another master's command arrived within window_cycles for run() and home()
  // Faults on one arriving while this hand sends commands, requested the cycle's request
  void watch_other_master(LoopState& loop, std::uint64_t cycle, HandLifecycle requested, long window_cycles);

  // Marks the link settled settle_cycles after the first frames, reporting what is still empty
  void watch_settle(LoopState& loop, const ActuatorStatus& actuator_status, std::uint64_t cycle,
                    long settle_cycles);

  // Logs each actuator error, and in a run counts new errors and enable losses per actuator
  // Faults at kErrorLimit or on an actuator not back within its recovery time
  // LooseSafe counts and faults on nothing, Safe does not count UnderVoltage
  void watch_actuator_errors(LoopState& loop, const ActuatorStatus& actuator_status,
                             std::uint64_t cycle);

  // The only place drive evidence moves the observed lifecycle, and the stop timeout
  void watch_drive_state(LoopState& loop, bool receiving, bool write_ok, std::uint64_t cycle,
                         long stop_timeout_cycles);

  void watch_homing(LoopState& loop, std::uint64_t cycle);

  void handle_control_loop_failure(const char* reason, std::uint64_t cycle);

  // Stamps the event with this cycle's time and queues it for the logging thread
  void push_event(RealtimeEvent event) noexcept;

  // ------------------- Event ring drain [logging thread] --------------------

  void run_event_logging_loop();
  void log_pending_events();

  // Folds an actuator's uncounted errors and clears, or tactile losses and returns, into the window
  // their first line opened
  // True for an event folded this way, which is not written
  [[nodiscard]] bool fold_repeat(const RealtimeEvent& event);

  // Writes and closes each window past kRepeatWindowNanoseconds, or every window if all
  void flush_repeats(bool all);

  // Writes the held fault record at the time of the cycle the hand faulted in
  // diagnostics follows its lines, empty when none came
  void write_fault(const std::string& diagnostics);

  // =============================== Variables ================================

  // -------------------- Config [all threads, read only] ---------------------

  // Fixed after construction, declaration order is constructor order

  // The object is fixed, its state belongs to the RT thread while the loop runs
  HandComms comms_;

  // The rate the hand sends its state at
  static constexpr long kPeriodNanoseconds = 2000000L;

  // Counted actuator errors and enable losses that fault a run, under Safe and StrictSafe
  static constexpr int kErrorLimit = 3;

  // A mean loop period at or above it warns
  static constexpr double kSlowLoopPeriodMs = 3.0;

  // -1 = unset
  int  rt_cpu_affinity_;

  bool auto_home_;

  // False only under AIDIN_HAND2_WORKSPACE_CLAMP=0
  bool workspace_clamp_enabled_;

  // How set_command() pulls a joint target into the workspace, as clamp() with this mode
  std::atomic<WorkspaceClamp> workspace_clamp_{WorkspaceClamp::Nearest};

  ConnectionMode connection_mode_;
  SafetyPolicy   actuator_safety_policy_;
  SafetyPolicy   tactile_safety_policy_;

  // interface_name_ is set again when connect() resolves "auto"
  std::string interface_name_;
  HandSide    hand_side_;

  // This hand's model, and the solver and actuators the loop uses from its composition
  HandModel                 hand_model_;
  const kinematics::Solver& solver_;
  ActuatorConstants         actuator_;

  // The sizes every public read and write follows
  const HandDescription& description_;

  // ---------------- Single thread: plain [RT, user, logging] ----------------

  // [RT]
  controllers::JointPositionController  joint_position_controller_;
  controllers::JointImpedanceController joint_impedance_controller_;

  // The last solved angle for joints FK could not solve
  std::array<double, kJointCount> last_valid_joint_rad_{};

  // CLOCK_REALTIME ns at the cycle start, the timestamp of the state and its events
  std::int64_t cycle_time_{0};

  // Written before the first frame, connect() reads it after wait_first_frame()
  RealtimeReport realtime_report_{};

  // Subtracted from every tactile reading, kept across connects until reset
  TactileSnapshot tactile_bias_{};

  // [user] one lifecycle call at a time, from connect to close
  std::mutex transition_mutex_;

  // The staging_ members are guarded by staging_mutex_, and the RT loop's holds write the command
  HandCommand staging_command_{};

  // The last config, republished to every new RT loop
  ControllerConfig staging_controller_config_{};

  // Stays empty, nothing writes it
  HandInfo staging_hand_info_{};

  mutable std::mutex  staging_mutex_;

  // Serializes the readers of the RT -> user buffers, which allow one consumer each
  mutable std::mutex          observation_mutex_;
  mutable HandSnapshot        last_state_{};
  mutable DiagnosticsSnapshot last_diagnostics_{};
  mutable TactileSnapshot     last_tactile_bias_{};

  // The RT thread lives for one link, the logging thread until close()
  std::thread rt_thread_;
  std::thread event_logging_thread_;

  // [logging]
  std::uint64_t count_reported_dropped_{0};

  // The Critical record of a fault, held until the loop's final diagnostics arrive
  // fault_code_ 0 = none held
  std::uint16_t fault_code_{0};
  std::int64_t  fault_time_{0};
  std::string   fault_text_;

  // The counted errors of the latest run in count order, as "<index> <error>"
  std::vector<std::string> counted_errors_;

  // An actuator's uncounted errors for kRepeatWindowNanoseconds after its error line
  struct RepeatWindow {
    // Event time of that line, 0 = closed
    std::int64_t start{0};

    // Errors and enable losses counted, not written, and the clears between them
    int errors{0};
    int clears{0};

    // The last of them, a drive error code or 0 for an enable loss
    std::int32_t last_error{0};
  };
  std::array<RepeatWindow, kActuatorCount> repeat_windows_{};

  // Tactile losses and returns after a loss line, last_error the frames of the last loss
  RepeatWindow tactile_repeat_window_{};

  // ------------- Cross thread: buffer [user <-> RT -> logging] --------------

  // [user -> RT]
  RealtimeBuffer<HandCommand>      command_buffer_;
  RealtimeBuffer<ControllerConfig> controller_config_buffer_;

  // [RT -> user]
  mutable RealtimeBuffer<HandSnapshot>        state_buffer_;
  mutable RealtimeBuffer<DiagnosticsSnapshot> diagnostics_buffer_;
  mutable RealtimeBuffer<TactileSnapshot>     tactile_bias_buffer_;

  // [RT -> logging]
  RealtimeEventRing event_ring_;
  RealtimeBuffer<DiagnosticsSnapshot> fault_diagnostics_buffer_;

  // ------------- Cross thread: atomic [RT <-> user <-> logging] -------------

  // Prefixes
  //   request_   gate held until consumed
  //   requested_ standing request, held until the next public call changes it
  //   check_     observation
  //   active_    in progress
  //   result_    outcome
  //   count_     counter
  //   last_      previous value

  // Request, read by RT as the TX input, and Disconnected is the loop's exit signal
  std::atomic<HandLifecycle> requested_lifecycle_{HandLifecycle::Disconnected};

  // Fact, written by RT while the loop runs and by the user thread once it has ended
  std::atomic<HandLifecycle> lifecycle_{HandLifecycle::Disconnected};

  // Written before the release store of Faulted, read after the acquire
  FaultCause fault_cause_{};

  // Quick stop until the drives confirm it, then the RT loop clears it and stores Connected
  std::atomic<bool> stop_pending_{false};

  // interrupt() raises it, a wait that read an older value gives up
  std::atomic<std::uint64_t> requested_interrupt_epoch_{0};
  std::atomic<const char*>   requested_interrupt_by_{"another call"};

  // A Faulted the user thread asks the RT loop to enter, 0 = none
  std::atomic<std::uint16_t> request_fault_code_{0};

  // Fault reset in Connected, the one TX outside Running, until clear_fault() lowers it
  std::atomic<bool> request_error_clear_{false};

  // Homing, home() requests, the RT loop runs it and mirrors the result back
  std::atomic<HomingState> homing_state_{HomingState::NotRun};
  std::atomic<bool> request_homing_{false};
  std::atomic<bool> active_homing_{false};
  std::atomic<bool> result_homing_{false};

  // Pose hold, run() requests it and the RT loop fills the pose, held until the first command
  std::atomic<bool> request_hold_{false};
  std::atomic<bool> active_hold_{false};

  // Tactile bias request from set_tactile_bias() or reset_tactile_bias(), taken by the RT loop
  std::atomic<TactileBiasRequest> request_tactile_bias_{TactileBiasRequest::None};

  // Link, check_first_frame_ ends the connect() wait, check_settled_ the settle wait
  // check_frames_seen_ names the frames a failed connect() missed
  std::atomic<bool>          check_first_frame_{false};
  std::atomic<bool>          check_settled_{false};
  std::atomic<std::uint16_t> check_frames_seen_{0};

  // Another master's command arrived within kOtherMasterWindowMs, which run() and home() refuse
  std::atomic<bool> check_other_master_{false};

  // What an event left on each actuator, overriding the issue the RT loop reports
  std::array<std::atomic<ActuatorIssue>, kActuatorCount> result_issue_{};

  // Commands refused for an invalid value
  std::atomic<std::uint64_t> count_rejected_command_{0};

  std::array<RejectionLog, static_cast<std::size_t>(SetCall::WorkspaceClamp) + 1> rejection_logs_{};

  // Destroy gate, one-shot, every public call is refused once it is set
  std::atomic<bool> request_destroy_{false};

  // Event logging thread run flag
  std::atomic<bool> event_logging_running_{false};

  // Where the process exit handlers find this hand, nullptr when every slot was taken
  ExitSlot* exit_slot_{nullptr};
};

}  // namespace aidin_hand2
