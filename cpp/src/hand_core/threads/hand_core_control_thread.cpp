#include "hand_core/hand_core.hpp"

#include <time.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <exception>
#include <limits>
#include <string>
#include <type_traits>
#include <variant>

#include "hand_core/kinematics/kinematics.hpp"
#include "hand_core/util/monotonic_clock.hpp"
#include "hand_core/util/realtime_setup.hpp"
#include "logging/log.hpp"

namespace aidin_hand2
{

namespace
{

// Silence longer than this is a lost link, converted to cycles when the loop starts
constexpr long kCommunicationLossTimeoutMs = 100;

// A stop the drives have not confirmed by then faults the hand
constexpr long kStopTimeoutMs = 1000;

// After the first frames, what the hand's buffer still holds empty then is missing, not late
constexpr long kSettleMs = 1000;

// The window loop_health.period_ms is the mean over
constexpr long kPeriodWindowMs = 1000;

// Quick stop frames sent after a fault that left the link up, before the loop ends
constexpr int kFaultQuickStopCycles = 30;

// How long a running actuator has to be back in Operation Enabled without an error, and the
// longer time Safe gives an UnderVoltage, which a sagging supply can hold for a while
constexpr long kRecoveryMs             = 100;
constexpr long kUnderVoltageRecoveryMs = 1000;

// Joint index of an active joint: thumb j0..j3, then j1..j3 of each long finger, skipping each j4
std::size_t joint_of_active(std::size_t active);

// The issue a homing failure leaves on each actuator it names
ActuatorIssue homing_issue(HomingOutcome outcome);

}  // namespace

// ------------------------------- Control loop -------------------------------

void HandCore::run_control_loop()
{
  // This frame and the ones below it stay in RAM while the loop runs
  const auto stack_top = reinterpret_cast<std::uintptr_t>(__builtin_frame_address(0));
  const std::uintptr_t stack_floor = locked_stack_floor(stack_top);
  realtime_report_ =
      apply_realtime_scheduling(stack_floor, stack_top, this, sizeof(*this), rt_cpu_affinity_);

  // Outside the try, so the failure handler can record the cycle it died on
  std::uint64_t cycle_count = 0;
  try {

  LoopState loop{};

  const long communication_loss_cycles =
      std::max<long>(1, kCommunicationLossTimeoutMs * 1000000L / kPeriodNanoseconds);
  const long stop_timeout_cycles = std::max<long>(1, kStopTimeoutMs * 1000000L / kPeriodNanoseconds);
  const long settle_cycles = std::max<long>(1, kSettleMs * 1000000L / kPeriodNanoseconds);
  const long period_window_cycles = std::max<long>(1, kPeriodWindowMs * 1000000L / kPeriodNanoseconds);
  constexpr float kCycleMs = static_cast<float>(kPeriodNanoseconds) / 1000000.0F;

  long next_wakeup = now_nanoseconds();

  // ------------------------------ loop start ----------------------------------

  // The loop lives while the request is not Disconnected
  // Faulted ends it too, once the quick stop cycles of a fault that left the link up are sent
  while (true) {
    const HandLifecycle requested = requested_lifecycle_.load(std::memory_order_relaxed);
    if (requested == HandLifecycle::Disconnected) break;
    HandLifecycle observed = lifecycle_.load(std::memory_order_relaxed);
    if (observed == HandLifecycle::Faulted && loop.fault_quick_stop_cycles == 0) break;

    // A process exit handler asks for the quick stop as stop() does
    if (exit_slot_ != nullptr && exit_slot_->stop_requested.exchange(false, std::memory_order_relaxed) &&
        requested == HandLifecycle::Running) {
      stop_pending_.store(true, std::memory_order_relaxed);
      requested_lifecycle_.store(HandLifecycle::Connected, std::memory_order_relaxed);
    }

    // A Faulted a user thread asked for, entered here so this thread stays its only writer
    if (observed != HandLifecycle::Faulted) {
      if (const std::uint16_t code = request_fault_code_.exchange(0); code != 0) {
        enter_faulted(loop, code, cycle_count, 0, true);
        observed = HandLifecycle::Faulted;
      }
    }

    const long cycle_start = now_nanoseconds();
    cycle_time_ = system_nanoseconds();

    // Actual gap between cycle starts, none on the first cycle
    if (loop.previous_cycle_start != 0) {
      loop.period_window_ms += static_cast<double>(cycle_start - loop.previous_cycle_start) / 1000000.0;
      ++loop.period_window_cycles;
      const bool closed = loop.period_window_cycles >= period_window_cycles;
      if (closed || !loop.period_averaged) {
        loop.mean_period_ms = loop.period_window_ms / static_cast<double>(loop.period_window_cycles);
      }
      if (closed) {
        loop.period_averaged      = true;
        loop.period_window_ms     = 0.0;
        loop.period_window_cycles = 0;

        // Logged on the change, as a slow loop would otherwise log every second
        if (const bool slow = loop.mean_period_ms >= kSlowLoopPeriodMs; slow != loop.period_slow) {
          loop.period_slow = slow;
          push_event({slow ? RealtimeEventKind::LoopPeriodSlow : RealtimeEventKind::LoopPeriodNormal, cycle_count,
                      -1, static_cast<std::int32_t>(loop.mean_period_ms * 1000.0)});
        }
      }
    }
    loop.previous_cycle_start = cycle_start;

    // 1) Take the input
    // Only Running reaches the wire: a stop is dominated by quick stop, Connected has no TX
    command_buffer_.read(loop.active_command);
    controller_config_buffer_.read(loop.active_controller_config);
    const HandCommand command =
        (requested == HandLifecycle::Running) ? loop.active_command : HandCommand{};

    // Outside Running the homing request is dropped rather than started, closing the race with stop()
    // active_homing_ rises before request_homing_ falls, so is_homing() never reads both false
    if (request_homing_.load()) {
      if (requested == HandLifecycle::Running && observed != HandLifecycle::Faulted) {
        active_homing_.store(true);
        (void)comms_.start_homing();
      } else {
        homing_state_.store(HomingState::NotRun, std::memory_order_relaxed);
      }
      request_homing_.store(false);
    }

    // 2) Observe the hand
    HandState hand_state{};
    ActuatorStatus actuator_status{};
    (void)comms_.read(hand_state, actuator_status);
    fill_joint_state(hand_state);
    apply_tactile_bias(hand_state, cycle_count);
    hand_state.timestamp = cycle_time_;

    // 3) Watch the link and the drives
    const bool receiving = watch_link(loop, cycle_count, communication_loss_cycles);
    watch_settle(loop, actuator_status, cycle_count, settle_cycles);
    watch_actuator_errors(loop, actuator_status, cycle_count);
    observed = lifecycle_.load(std::memory_order_relaxed);

    // 4) Control
    // The hold pose comes from this cycle's own observation, so it cannot be stale
    if (request_hold_.exchange(false, std::memory_order_relaxed)) {
      set_command_to_position_hold(hand_state);
    }
    canfd::CommandFrames frames{};
    bool write_ok = true;

    // Nothing is sent once the link has faulted: no node acknowledges a frame then, so it waits
    // in the adapter queue and reaches the hand only when the bus comes back
    const bool link_down = observed == HandLifecycle::Faulted && loop.fault_quick_stop_cycles == 0;
    const bool stopping = observed == HandLifecycle::Faulted || stop_pending_.load(std::memory_order_relaxed);
    const bool clearing = !stopping && observed == HandLifecycle::Connected &&
                          request_error_clear_.load(std::memory_order_relaxed);
    const bool control_session =
        !link_down && (stopping || clearing || requested == HandLifecycle::Running);
    if (control_session) {
      frames = command_to_frames(command, loop.active_controller_config, hand_state, actuator_status);

      // Re-read, because a stop() may have landed during this same cycle
      const bool quick_stop = stopping || stop_pending_.load(std::memory_order_relaxed) ||
                              (!clearing && requested_lifecycle_.load(std::memory_order_relaxed) !=
                                                HandLifecycle::Running);
      const TransmitMode mode = quick_stop ? TransmitMode::QuickStop
                                : clearing ? TransmitMode::ClearError
                                           : TransmitMode::Control;
      write_ok = comms_.write(frames, mode);

      // A full TX queue is not a lost link, and treating it as one loops recovery against failure
      const int tx_errno = comms_.last_transmit_errno();
      const bool tx_transient = tx_errno == EAGAIN || tx_errno == EWOULDBLOCK || tx_errno == ENOBUFS;
      if (!write_ok && !tx_transient && observed != HandLifecycle::Faulted) {
        enter_faulted(loop, error_code::kTransmitFailed, cycle_count, tx_errno, false);
        observed = HandLifecycle::Faulted;
      }
      if (tx_transient) write_ok = true;
    }
    if (observed == HandLifecycle::Faulted && loop.fault_quick_stop_cycles > 0) {
      --loop.fault_quick_stop_cycles;
    }

    // 5) Judge the stop and the homing
    watch_drive_state(loop, receiving, write_ok, cycle_count, stop_timeout_cycles);
    watch_homing(loop, cycle_count);

    // 6) Publish and wait
    // Before homing succeeds set_command() is refused, so the held idle is the SDK's, not a command
    const bool homed = homing_state_.load(std::memory_order_relaxed) == HomingState::Succeeded;
    const bool internal = stopping || stop_pending_.load(std::memory_order_relaxed) || comms_.is_homing() ||
                          !homed || active_hold_.load(std::memory_order_relaxed);
    const CommandSource source = !control_session || clearing ? CommandSource::None
                                 : internal                   ? CommandSource::Internal
                                                              : CommandSource::Command;
    fill_commanded(hand_state.commanded, loop.active_command, frames, source);
    state_buffer_.write(hand_state);

    // lifecycle, alert and the counters the user thread owns are added by diagnostics()
    const long cycle_end = now_nanoseconds();
    const double compute_ms = static_cast<double>(cycle_end - cycle_start) / 1000000.0;
    if ((cycle_end - cycle_start) > kPeriodNanoseconds) ++loop.deadline_misses;
    ++cycle_count;
    Diagnostics diagnostics{};
    diagnostics.loop_health.cycles          = cycle_count;
    diagnostics.loop_health.deadline_misses = loop.deadline_misses;
    diagnostics.loop_health.period_ms       = loop.mean_period_ms;
    diagnostics.loop_health.compute_ms      = compute_ms;
    comms_.fill_link_health(diagnostics.link_health, static_cast<std::uint32_t>(communication_loss_cycles),
                            kCycleMs);

    // A slot still all 0 after the settle time is an actuator that never reported
    const bool judge_silence = loop.settled && connection_mode_ != ConnectionMode::TactileOnly;
    const std::array<bool, kActuatorCount>& disabled = comms_.disabled_actuators();
    for (std::size_t i = 0; i < kActuatorCount; ++i) {
      diagnostics.actuator_health[i].enabled             = actuator_status.enabled[i];
      diagnostics.actuator_health[i].actuator_error_code = actuator_status.error_code[i];
      if (judge_silence && actuator_status.silent[i] && !disabled[i]) {
        diagnostics.actuator_health[i].issue = ActuatorIssue::NoResponse;
      }
    }
    diagnostics_buffer_.write(diagnostics);
    loop.last_diagnostics = diagnostics;

    // What an exit handler waits on: the drives may still be following a command
    if (exit_slot_ != nullptr) {
      exit_slot_->moving.store(requested_lifecycle_.load(std::memory_order_relaxed) == HandLifecycle::Running ||
                                   stop_pending_.load(std::memory_order_relaxed),
                               std::memory_order_relaxed);
    }

    // An overrun proceeds immediately instead of skipping the cycle
    next_wakeup += kPeriodNanoseconds;
    sleep_until_nanoseconds(next_wakeup);
  }

  // The values the loop ended in Faulted with, as diagnostics() shows them, for the fault record
  if (lifecycle_.load(std::memory_order_relaxed) == HandLifecycle::Faulted) {
    Diagnostics recorded = loop.last_diagnostics;
    add_recorded_values(recorded);
    recorded.alert      = Alert::Error;
    recorded.lifecycle  = HandLifecycle::Faulted;
    recorded.error_code = fault_cause_.code;
    fault_diagnostics_buffer_.write(recorded);
    push_event({RealtimeEventKind::FaultRecorded, cycle_count, -1, fault_cause_.code, loop.fault_counted});
  }
  } catch (const std::exception& loop_exception) {
    // The loop returns values instead of throwing, so reaching here is an SDK bug
    handle_control_loop_failure(loop_exception.what(), cycle_count);
  } catch (...) {
    handle_control_loop_failure("unknown exception", cycle_count);
  }

  // Nothing is sent once the loop is gone, so an exit handler has nothing to wait for
  if (exit_slot_ != nullptr) exit_slot_->moving.store(false, std::memory_order_relaxed);
  release_realtime_memory(stack_floor, stack_top, this, sizeof(*this));
}

// ------------------------------ Loop internals ------------------------------

// A lost hand frame makes the state stale, so it faults from any lifecycle and only clear_fault()
// recovers. A lost tactile frame faults only a running hand under a StrictSafe tactile policy, and
// the rest show it in link_health
bool HandCore::watch_link(LoopState& loop, std::uint64_t cycle, long loss_cycles)
{
  // Mirror the frames for the connect() wait
  const std::uint16_t seen = comms_.frames_seen();
  check_frames_seen_.store(seen, std::memory_order_relaxed);
  if (!loop.first_frame_reported && required_frames_arrived(seen)) {
    loop.first_frame_reported = true;
    loop.first_frame_cycle    = cycle;
    check_first_frame_.store(true, std::memory_order_relaxed);
  }
  if (!loop.first_frame_reported) {
    return false;
  }

  const bool reads_hand = connection_mode_ != ConnectionMode::TactileOnly;
  const std::uint16_t lost = comms_.frames_lost(static_cast<std::uint32_t>(loss_cycles));
  const std::uint16_t hand_lost = reads_hand ? (lost & canfd::kHandFrameMask) : 0;
  const bool watches_tactile = connection_mode_ == ConnectionMode::HandAndTactile &&
                               tactile_safety_policy_ == SafetyPolicy::StrictSafe &&
                               lifecycle_.load(std::memory_order_relaxed) == HandLifecycle::Running;
  const std::uint16_t tactile_lost = watches_tactile ? (lost & canfd::kTactileFrameMask) : 0;

  // The loop does not run on after a lost link, so this is the only report of the silence
  // With the hand frames still arriving the drives can still take the quick stop
  if ((hand_lost | tactile_lost) != 0 && lifecycle_.load(std::memory_order_relaxed) != HandLifecycle::Faulted) {
    const auto anomaly = static_cast<std::int32_t>(comms_.last_receive_anomaly());
    enter_faulted(loop, error_code::kReceiveLost, cycle, anomaly, hand_lost == 0,
                  static_cast<std::int32_t>(hand_lost | tactile_lost));
  }
  return hand_lost == 0;
}

void HandCore::watch_settle(LoopState& loop, const ActuatorStatus& actuator_status, std::uint64_t cycle,
                            long settle_cycles)
{
  if (loop.settled || !loop.first_frame_reported) return;
  if (cycle - loop.first_frame_cycle < static_cast<std::uint64_t>(settle_cycles)) return;
  loop.settled = true;
  check_settled_.store(true, std::memory_order_release);

  // What the mode reads but did not get, which connect() does not wait for in every mode
  std::uint16_t reads = 0;
  if (connection_mode_ != ConnectionMode::TactileOnly) reads |= canfd::kHandFrameMask;
  if (connection_mode_ != ConnectionMode::HandOnly) reads |= canfd::kTactileFrameMask;
  const std::uint16_t missing = reads & static_cast<std::uint16_t>(~comms_.frames_seen());

  std::int32_t silent = 0;
  if (connection_mode_ != ConnectionMode::TactileOnly) {
    const std::array<bool, kActuatorCount>& disabled = comms_.disabled_actuators();
    for (std::size_t i = 0; i < kActuatorCount; ++i) {
      if (actuator_status.silent[i] && !disabled[i]) silent |= (1 << i);
    }
  }
  if (missing != 0 || silent != 0) {
    push_event({RealtimeEventKind::LinkSettled, cycle, -1, missing, silent});
  }
}

// A run counts from 0, homing and a pending stop being outside it. Each actuator counts once for a
// new error or for leaving Operation Enabled without one, LooseSafe counts nothing and Safe leaves
// out UnderVoltage. The control word ladder resets and re-enables the actuator either way, and
// outside LooseSafe one not back within its recovery time faults the hand, counted or not
void HandCore::watch_actuator_errors(LoopState& loop, const ActuatorStatus& actuator_status,
                                     std::uint64_t cycle)
{
  const bool counting = lifecycle_.load(std::memory_order_relaxed) == HandLifecycle::Running &&
                        !comms_.is_homing() && !stop_pending_.load(std::memory_order_relaxed);
  const bool timed = hand_safety_policy_ != SafetyPolicy::LooseSafe;
  const std::array<bool, kActuatorCount>& disabled = comms_.disabled_actuators();
  const auto recovery_ms = [this](ActuatorErrorCode code) {
    return hand_safety_policy_ == SafetyPolicy::Safe && code == ActuatorErrorCode::UnderVoltageError
               ? kUnderVoltageRecoveryMs
               : kRecoveryMs;
  };
  const auto recovery_end = [&](ActuatorErrorCode code) {
    return cycle + static_cast<std::uint64_t>(recovery_ms(code) * 1000000L / kPeriodNanoseconds);
  };

  if (counting && !loop.counting) {
    loop.error_count      = 0;
    loop.previous_enabled = actuator_status.enabled;

    // An actuator still in error when the run begins gets its recovery time from here, uncounted
    for (std::size_t i = 0; i < kActuatorCount; ++i) {
      const bool down = actuator_status.error_code[i] != ActuatorErrorCode::None || !actuator_status.enabled[i];
      loop.recovery_deadline[i] = timed && !disabled[i] && down ? recovery_end(actuator_status.error_code[i]) : 0;
    }
  }
  loop.counting = counting;

  std::array<bool, kActuatorCount> error_set{};
  std::array<bool, kActuatorCount> enable_lost{};
  std::array<int, kActuatorCount>  ordinal{};
  std::int32_t not_recovered = 0;
  int count = loop.error_count;
  for (std::size_t i = 0; i < kActuatorCount; ++i) {
    const ActuatorErrorCode code = actuator_status.error_code[i];
    if (code != loop.previous_error_code[i]) {
      if (code == ActuatorErrorCode::None) {
        push_event({RealtimeEventKind::ActuatorErrorCleared, cycle, static_cast<std::int32_t>(i), 0});
      } else {
        error_set[i] = true;
      }
      loop.previous_error_code[i] = code;
    }
    // An enable lost with an error code is that error, so only one without counts on its own
    if (counting && !disabled[i] && loop.previous_enabled[i] && !actuator_status.enabled[i] &&
        code == ActuatorErrorCode::None) {
      enable_lost[i] = true;
    }
    if (counting) loop.previous_enabled[i] = actuator_status.enabled[i];

    const bool waived = hand_safety_policy_ == SafetyPolicy::LooseSafe ||
                        (error_set[i] && hand_safety_policy_ == SafetyPolicy::Safe &&
                         code == ActuatorErrorCode::UnderVoltageError);
    if (counting && !disabled[i] && (error_set[i] || enable_lost[i]) && !waived) ordinal[i] = ++count;

    // The time runs from the first of a row of errors, and a later one may only shorten it
    if (counting && timed && !disabled[i]) {
      std::uint64_t& deadline = loop.recovery_deadline[i];
      if (code == ActuatorErrorCode::None && actuator_status.enabled[i]) {
        deadline = 0;
      } else {
        if (error_set[i] || enable_lost[i]) {
          deadline = deadline == 0 ? recovery_end(code) : std::min(deadline, recovery_end(code));
        }
        if (deadline != 0 && cycle >= deadline) not_recovered |= (1 << i);
      }
    }
  }

  // The cycle that reaches the limit lists every actuator in error then, instead of counting past it
  if (count >= kErrorLimit && loop.error_count < kErrorLimit &&
      lifecycle_.load(std::memory_order_relaxed) != HandLifecycle::Faulted) {
    loop.error_count = count;
    std::int32_t in_error = 0;
    for (std::size_t i = 0; i < kActuatorCount; ++i) {
      if (disabled[i] || (actuator_status.error_code[i] == ActuatorErrorCode::None && !enable_lost[i])) continue;
      in_error |= (1 << i);
      record_issue(i, ActuatorIssue::ErrorLimitReached);
    }
    enter_faulted(loop, error_code::kErrorLimitReached, cycle, 0, true, in_error);
    for (std::size_t i = 0; i < kActuatorCount; ++i) {
      if (!(in_error & (1 << i))) continue;
      push_event({RealtimeEventKind::FaultActuator, cycle, static_cast<std::int32_t>(i),
                  static_cast<std::int32_t>(actuator_status.error_code[i]), ordinal[i]});
    }
    return;
  }
  loop.error_count = count;

  for (std::size_t i = 0; i < kActuatorCount; ++i) {
    if (error_set[i]) {
      push_event({RealtimeEventKind::ActuatorErrorSet, cycle, static_cast<std::int32_t>(i),
                  static_cast<std::int32_t>(actuator_status.error_code[i]), ordinal[i]});
    }
    if (enable_lost[i]) {
      push_event({RealtimeEventKind::ActuatorEnableLost, cycle, static_cast<std::int32_t>(i), 0, ordinal[i]});
    }
  }

  if (not_recovered != 0 && lifecycle_.load(std::memory_order_relaxed) != HandLifecycle::Faulted) {
    for (std::size_t i = 0; i < kActuatorCount; ++i) {
      if (not_recovered & (1 << i)) record_issue(i, ActuatorIssue::ErrorClearFailed);
    }
    enter_faulted(loop, error_code::kErrorClearFailed, cycle, 0, true, not_recovered);
    for (std::size_t i = 0; i < kActuatorCount; ++i) {
      if (!(not_recovered & (1 << i))) continue;
      const ActuatorErrorCode code = actuator_status.error_code[i];
      push_event({RealtimeEventKind::FaultActuator, cycle, static_cast<std::int32_t>(i),
                  static_cast<std::int32_t>(code), static_cast<std::int32_t>(recovery_ms(code))});
    }
  }
}

// The evidence the drives left the last command behind, so a first frame is not enough
// receiving gates every verdict, because a stale status word proves nothing
void HandCore::watch_drive_state(LoopState& loop, bool receiving, bool write_ok, std::uint64_t cycle,
                                 long stop_timeout_cycles)
{
  const HandLifecycle requested = requested_lifecycle_.load(std::memory_order_relaxed);
  const HandLifecycle observed  = lifecycle_.load(std::memory_order_relaxed);
  if (observed == HandLifecycle::Faulted) return;

  // The frames connect() waits for prove the link, whatever the drives are doing
  if (observed == HandLifecycle::Disconnected && loop.first_frame_reported) {
    lifecycle_.store(HandLifecycle::Connected, std::memory_order_release);
  }

  // A stop ends in Connected once confirmed, and in Faulted once it has taken too long
  if (stop_pending_.load(std::memory_order_relaxed)) {
    ++loop.stop_cycles;
    if (receiving && comms_.quick_stop_attained()) {
      lifecycle_.store(HandLifecycle::Connected, std::memory_order_release);
      stop_pending_.store(false, std::memory_order_release);
      loop.stop_cycles = 0;
    } else if (loop.stop_cycles > stop_timeout_cycles) {
      const std::uint16_t code =
          receiving && write_ok ? error_code::kQuickStopTimeout : error_code::kQuickStopUnconfirmed;
      for (std::size_t i = 0; i < kActuatorCount; ++i) {
        if (comms_.quick_stop_pending(i)) record_issue(i, ActuatorIssue::StopUnconfirmed);
      }
      enter_faulted(loop, code, cycle, 0, true);
      loop.stop_cycles = 0;
    }
    return;
  }
  loop.stop_cycles = 0;
  if (!receiving) return;

  // Confirmed Running stays until a stop or a fault: one actuator dropping out is masked instead
  if (requested == HandLifecycle::Running && observed != HandLifecycle::Running &&
      comms_.drives_enabled()) {
    lifecycle_.store(HandLifecycle::Running, std::memory_order_release);
  }
}

// The single completion point for every homing path, blocking home() included
void HandCore::watch_homing(LoopState& loop, std::uint64_t cycle)
{
  const bool homing_active = comms_.is_homing();
  if (homing_active) {
    const HomingPhase phase = comms_.homing_phase();
    if (!loop.homing_was_active || phase != loop.previous_homing_phase) {
      push_event({RealtimeEventKind::HomingPhaseEntered, cycle, -1, static_cast<std::int32_t>(phase)});
      loop.previous_homing_phase = phase;
    }
  }
  loop.homing_was_active = homing_active;

  if (!active_homing_.load(std::memory_order_relaxed) || comms_.is_homing()) {
    return;
  }
  const bool homing_ok = comms_.last_homing_outcome() == HomingOutcome::Succeeded;

  // A stop or a fault cancels the sequence, which leaves no origin and is no homing failure
  const bool interrupted =
      !homing_ok && (stop_pending_.load(std::memory_order_relaxed) ||
                     lifecycle_.load(std::memory_order_relaxed) == HandLifecycle::Faulted ||
                     requested_lifecycle_.load(std::memory_order_relaxed) != HandLifecycle::Running);

  if (homing_ok) {
    set_command_to_home_hold();
  } else if (!interrupted) {
    // A failed homing returns to Connected, so the Idle latched at the request is quick stopped
    stop_pending_.store(true, std::memory_order_relaxed);
    HandLifecycle running = HandLifecycle::Running;
    (void)requested_lifecycle_.compare_exchange_strong(running, HandLifecycle::Connected);
  }

  result_homing_.store(homing_ok, std::memory_order_relaxed);
  homing_state_.store(homing_ok      ? HomingState::Succeeded
                      : interrupted ? HomingState::NotRun
                                    : HomingState::Failed,
                      std::memory_order_relaxed);
  // Released last, so once is_homing() reads false home() sees this result and state, and a
  // command sent after home() returns is not overwritten by the hold
  active_homing_.store(false, std::memory_order_release);

  if (interrupted) {
    push_event({RealtimeEventKind::HomingInterrupted, cycle, -1, 0});
    return;
  }

  std::int32_t failed_mask = 0;
  if (!homing_ok) {
    const auto& failed = comms_.last_homing_failed_actuators();
    const ActuatorIssue issue = homing_issue(comms_.last_homing_outcome());
    for (std::size_t i = 0; i < kActuatorCount; ++i) {
      if (!failed[i]) continue;
      failed_mask |= (1 << i);
      record_issue(i, issue);
    }
  }
  push_event({homing_ok ? RealtimeEventKind::HomingCompleted : RealtimeEventKind::HomingFailed, cycle, -1,
              static_cast<std::int32_t>(comms_.last_homing_outcome()), failed_mask});
}

void HandCore::enter_faulted(LoopState& loop, std::uint16_t code, std::uint64_t cycle,
                             std::int32_t detail, bool quick_stop, std::int32_t mask)
{
  fault_cause_ = {code, cycle, detail};
  loop.fault_counted = loop.counting ? loop.error_count : 0;

  // Releases a blocking call that is still waiting, and a pending stop is settled by the fault
  lifecycle_.store(HandLifecycle::Faulted, std::memory_order_release);
  stop_pending_.store(false, std::memory_order_relaxed);
  loop.fault_quick_stop_cycles = quick_stop ? kFaultQuickStopCycles : 0;

  RealtimeEventKind kind = RealtimeEventKind::FaultEntered;
  if (code == error_code::kReceiveLost) kind = RealtimeEventKind::ReceiveSilence;
  if (code == error_code::kTransmitFailed) kind = RealtimeEventKind::TransmitFailure;
  if (code == error_code::kErrorLimitReached) kind = RealtimeEventKind::ErrorLimitReached;

  // The loop's own recovery time names actuators, a clear_fault() that left errors behind does not
  if (code == error_code::kErrorClearFailed && mask != 0) kind = RealtimeEventKind::ErrorNotCleared;
  push_event({kind, cycle, -1, kind == RealtimeEventKind::FaultEntered ? code : detail, mask});
}

void HandCore::push_event(RealtimeEvent event) noexcept
{
  event.time = cycle_time_;
  (void)event_ring_.push(event);
}

// Before homing the encoders mean no pose yet, so FK returns NaN
// A joint that did not solve keeps its last valid angle, because a NaN would seed a controller
void HandCore::fill_joint_state(HandState& hand_state)
{
  std::array<int, kActuatorCount> encoder{};
  for (std::size_t i = 0; i < kActuatorCount; ++i) {
    encoder[i] = static_cast<int>(hand_state.actuators.position_count[i]);
  }
  std::array<double, kinematics::JOINT_NUM> joint_rad{};

  // Fingertip positions are not carried in HandState
  std::array<double, kinematics::TASK_NUM>  task{};
  solver_.fk_actuator_to_joint(encoder, joint_rad, task);
  for (std::size_t i = 0; i < kJointCount; ++i) {
    if (std::isfinite(joint_rad[i])) {
      last_valid_joint_rad_[i] = joint_rad[i];
    }
    hand_state.joints.position_rad[i] = last_valid_joint_rad_[i];
  }

  // Velocity on every joint through the Jacobians, effort on the active ones, the passive j4 having
  // no actuator to take it from
  hand_state.joints.velocity_rad_s = kinematics::fk_actuator_to_joint_velocity(solver_, actuator_, hand_state);
  const std::array<double, kActiveJointCount> effort =
      kinematics::fk_actuator_to_joint_effort(solver_, actuator_, hand_state);
  hand_state.joints.effort_Nm.fill(std::numeric_limits<double>::quiet_NaN());
  for (std::size_t active = 0; active < kActiveJointCount; ++active) {
    hand_state.joints.effort_Nm[joint_of_active(active)] = effort[active];
  }
}

void HandCore::apply_tactile_bias(HandState& hand_state, std::uint64_t cycle)
{
  const TactileBiasRequest request = request_tactile_bias_.exchange(TactileBiasRequest::None);
  if (request == TactileBiasRequest::Set) {
    tactile_bias_ = hand_state.tactile;
  } else if (request == TactileBiasRequest::Reset) {
    tactile_bias_ = TactileState{};
  }
  if (request != TactileBiasRequest::None) {
    tactile_bias_buffer_.write(tactile_bias_);
    const RealtimeEventKind kind = request == TactileBiasRequest::Set ? RealtimeEventKind::TactileBiasSet
                                                                      : RealtimeEventKind::TactileBiasReset;
    push_event({kind, cycle, -1, 0});
  }

  for (std::size_t finger = 0; finger < kFingerCount; ++finger) {
    for (std::size_t taxel = 0; taxel < kTactileTaxelsPerFinger; ++taxel) {
      hand_state.tactile.fingers[finger][taxel] -= tactile_bias_.fingers[finger][taxel];
    }
  }
  for (std::size_t taxel = 0; taxel < kPalmTactileCount; ++taxel) {
    hand_state.tactile.palm[taxel] -= tactile_bias_.palm[taxel];
  }
}

canfd::CommandFrames HandCore::command_to_frames(const HandCommand& command,
                                                 const ControllerConfig& controller_config,
                                                 const HandState& hand_state,
                                                 const ActuatorStatus& actuator_status)
{
  canfd::CommandFrames frames{};

  // The drive caps current at max_effort in CSP but not in CST, so CST clamps below
  for (std::size_t i = 0; i < kActuatorCount; ++i) {
    frames.max_effort[i] = static_cast<std::int16_t>(command.max_effort_pct[i]);
  }

  // Actuator and idle commands pass through, joint commands need IK and controller state
  if (const auto* c = std::get_if<ActuatorPositionCommand>(&command.controller)) {
    for (std::size_t i = 0; i < kActuatorCount; ++i) {
      frames.mode_of_operation[i] = canfd::mode_of_operation::kCSP;
      frames.target_position[i]   = static_cast<std::int32_t>(c->target[i]);
    }
  } else if (const auto* c = std::get_if<ActuatorEffortCommand>(&command.controller)) {
    for (std::size_t i = 0; i < kActuatorCount; ++i) {
      frames.mode_of_operation[i] = canfd::mode_of_operation::kCST;
      frames.target_effort[i]     = static_cast<std::int16_t>(
          std::clamp(c->target[i], -command.max_effort_pct[i], command.max_effort_pct[i]));
    }
  } else if (const auto* c = std::get_if<JointPositionCommand>(&command.controller)) {
    joint_position_controller_.compute(*c, controller_config.joint_position, hand_state, frames);
  } else if (const auto* c = std::get_if<JointImpedanceCommand>(&command.controller)) {
    joint_impedance_controller_.compute(*c, controller_config.joint_impedance, hand_state,
                                        command.max_effort_pct, frames);
  } else {
    // Idle, torque-free
    for (std::size_t i = 0; i < kActuatorCount; ++i) {
      frames.mode_of_operation[i] = canfd::mode_of_operation::kCST;
      frames.target_effort[i]     = 0;
    }
  }

  // An inactive controller must restart clean on re-entry
  if (!std::holds_alternative<JointPositionCommand>(command.controller))  joint_position_controller_.reset();
  if (!std::holds_alternative<JointImpedanceCommand>(command.controller)) joint_impedance_controller_.reset();

  // Masked actuators hold the measured position, because falling back to 0 would swing the hand
  for (std::size_t i = 0; i < kActuatorCount; ++i) {
    const bool masked = actuator_status.error_code[i] != ActuatorErrorCode::None || !actuator_status.enabled[i];
    if (!masked) continue;
    if (frames.mode_of_operation[i] == canfd::mode_of_operation::kCSP) {
      frames.target_position[i] = hand_state.actuators.position_count[i];
    } else {
      frames.target_effort[i] = 0;
    }
  }
  return frames;
}

// Keeps the thread from terminating the process, and leaves a trace
// Faulted is final for this loop: only clear_fault() recovers, while state() still reads
void HandCore::handle_control_loop_failure(const char* reason, std::uint64_t cycle)
{
  fault_cause_ = {error_code::kControlLoopTerminated, cycle, 0};

  // Releases a blocking call that is still waiting
  lifecycle_.store(HandLifecycle::Faulted, std::memory_order_release);

  // Says "without confirmation" because this path has no loop left to read the status words with
  log_critical(hand_side_, error_code::kControlLoopTerminated,
               std::string("control loop terminated, quick stop sent without confirmation (") + reason + ")");

  // Unlike a link fault the link is still up, and without the loop the drives hold the last
  // command, so quick stop is what leaves them torque-free
  try {
    canfd::CommandFrames frames{};
    for (int cycle = 0; cycle < kFaultQuickStopCycles; ++cycle) {
      (void)comms_.write(frames, TransmitMode::QuickStop);
      timespec pause{0, 2000000L};
      nanosleep(&pause, nullptr);
    }
  } catch (...) {
    // Letting anything out here would terminate the process
  }
}

void HandCore::fill_commanded(CommandedState& echo, const HandCommand& command,
                              const canfd::CommandFrames& frames, CommandSource source)
{
  const double unset = std::numeric_limits<double>::quiet_NaN();
  echo.source = source;
  echo.command_mode = to_command_mode(command.controller);
  echo.target.fill(unset);
  echo.setpoint_mode = SetpointMode::None;
  echo.setpoint.fill(unset);
  // The hand did not apply the command this cycle, so only its kind is kept
  if (source != CommandSource::Command) return;

  std::visit(
      [&echo](const auto& input) {
        if constexpr (!std::is_same_v<std::decay_t<decltype(input)>, Idle>) {
          echo.target = input.target;
        }
      },
      command.controller);

  if (frames.mode_of_operation[0] == canfd::mode_of_operation::kCSP) {
    echo.setpoint_mode = SetpointMode::ActuatorPosition;
    for (std::size_t i = 0; i < kActuatorCount; ++i) {
      echo.setpoint[i] = static_cast<double>(frames.target_position[i]);
    }
  } else {
    echo.setpoint_mode = SetpointMode::ActuatorEffort;
    for (std::size_t i = 0; i < kActuatorCount; ++i) {
      echo.setpoint[i] = static_cast<double>(frames.target_effort[i]);
    }
  }
}

// --------------------------------- Helpers ----------------------------------

namespace
{

std::size_t joint_of_active(std::size_t active)
{
  return active < 4 ? active : 5 + 4 * ((active - 4) / 3) + (active - 4) % 3;
}

ActuatorIssue homing_issue(HomingOutcome outcome)
{
  switch (outcome) {
    case HomingOutcome::EnableTimeout:   return ActuatorIssue::HomingEnableTimeout;
    case HomingOutcome::DisableTimeout:  return ActuatorIssue::HomingDisableTimeout;
    case HomingOutcome::ReEnableTimeout: return ActuatorIssue::HomingReEnableTimeout;
    case HomingOutcome::SetHomeError:    return ActuatorIssue::HomingSetHomeError;
    case HomingOutcome::SetHomeTimeout:  return ActuatorIssue::HomingSetHomeTimeout;
    case HomingOutcome::InProgress:
    case HomingOutcome::Succeeded:       break;
  }
  return ActuatorIssue::None;
}

}  // namespace

}  // namespace aidin_hand2
