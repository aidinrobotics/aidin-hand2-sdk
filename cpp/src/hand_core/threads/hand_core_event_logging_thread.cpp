#include "hand_core/hand_core.hpp"

#include <time.h>

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <string>
#include <system_error>

// flush_log
#include <aidin_hand2/logging/logging.hpp>

// Log text builders such as frame_list and diagnostics_text
#include "hand_core/lifecycle/action_check.hpp"
#include "hand_core/util/monotonic_clock.hpp"
#include "logging/log.hpp"

namespace aidin_hand2
{

namespace
{

// One control period, the longest an RT event waits before it is logged
constexpr long kEventLoggingPeriodNanoseconds = 2000000L;

// One flush per second, a warning and above are flushed as they are written
constexpr int kLoggingCyclesPerFlush = 500;

// Length of a repeat window, whose repeats are counted, not written
constexpr std::int64_t kRepeatWindowNanoseconds = 1000000000LL;

// Builds "<index>, <index>" from the bitmask, empty when no bit is set
std::string actuator_mask_text(std::int32_t mask);

// Builds ", <count> of <limit>", empty for an error the policy does not count
std::string count_text(std::int32_t count, int limit);

// Builds "<ms> ms" from us, with two decimals
std::string period_text(std::int32_t period_us);

}  // namespace

// ----------------------------- Event ring drain -----------------------------

// Turns the POD events the RT loop left in the ring into log lines
// It never touches control or comms
void HandCore::run_event_logging_loop()
{
  int cycles_until_flush = kLoggingCyclesPerFlush;
  bool running = true;
  while (running) {
    // The pass after running turns false still drains the ring
    running = event_logging_running_.load(std::memory_order_relaxed);

    // A failed pass is logged and the next pass still runs
    try {
      log_pending_events();
      flush_repeats(!running);
      if (!running) write_fault("");
      if (--cycles_until_flush <= 0 || !running) {
        flush_log();
        cycles_until_flush = kLoggingCyclesPerFlush;
      }
    } catch (const std::exception& pass_exception) {
      log_critical(hand_side_, std::string("event logging pass failed (") + pass_exception.what() + ")");
    } catch (...) {
      log_critical(hand_side_, "event logging pass failed (unknown exception)");
    }
    if (running) {
      timespec pause{0, kEventLoggingPeriodNanoseconds};
      nanosleep(&pause, nullptr);
    }
  }
}

// Each line is written at the time of the cycle its event happened in
void HandCore::log_pending_events()
{
  RealtimeEvent event{};
  const auto write = [this, &event](LogLevel level, std::uint16_t code, const std::string& text) {
    log_at(level, event.time, hand_side_, code, text);
  };

  // A fault's lines are held until the loop's final diagnostics join them in one record
  const auto hold_fault = [this, &event](std::uint16_t code, std::string text) {
    fault_code_ = code;
    fault_time_ = event.time;
    fault_text_ = std::move(text);
  };

  // Count 1 starts a run, which drops the list of the one before
  const auto note_counted = [this, &event](const std::string& error) {
    if (event.mask <= 0) return;
    counted_errors_.resize(std::min(counted_errors_.size(), static_cast<std::size_t>(event.mask - 1)));
    counted_errors_.push_back(std::to_string(event.actuator_index) + " " + error);
  };

  while (event_ring_.pop(event)) {
    if (fold_repeat(event)) continue;
    switch (event.kind) {
      case RealtimeEventKind::ActuatorErrorSet: {
        const std::string error = actuator_error_text(static_cast<ActuatorErrorCode>(event.detail));
        note_counted(error);
        write(LogLevel::Warn, 0, "actuator " + std::to_string(event.actuator_index) + " " + error +
                                     count_text(event.mask, kErrorLimit));
        break;
      }
      case RealtimeEventKind::ActuatorEnableLost:
        note_counted("EnableLost");
        write(LogLevel::Warn, 0, "actuator " + std::to_string(event.actuator_index) + " EnableLost" +
                                     count_text(event.mask, kErrorLimit));
        break;
      case RealtimeEventKind::ErrorLimitReached:
      case RealtimeEventKind::ErrorNotCleared: {
        // The actuator lines follow as FaultActuator events
        int named = 0;
        for (std::size_t i = 0; i < kActuatorCount; ++i) {
          if (event.mask & (1 << i)) ++named;
        }
        const std::string actuators = std::to_string(named) + (named == 1 ? " actuator" : " actuators");
        if (event.kind == RealtimeEventKind::ErrorLimitReached) {
          const std::string limit = std::to_string(kErrorLimit);
          hold_fault(error_code::kErrorLimitReached,
                     "actuator error limit reached (" + limit + " of " + limit + "), " + actuators + " in error:");
        } else {
          hold_fault(error_code::kErrorClearFailed, "actuator errors not cleared in time, " + actuators + ":");
        }
        break;
      }
      case RealtimeEventKind::FaultActuator: {
        const std::string error = event.detail == 0
                                      ? std::string("EnableLost")
                                      : actuator_error_text(static_cast<ActuatorErrorCode>(event.detail));
        const bool limit = fault_code_ == error_code::kErrorLimitReached;
        if (limit) note_counted(error);
        fault_text_ += "\nactuator " + std::to_string(event.actuator_index) + " " + error +
                       (!limit && event.mask > 0 ? " for " + std::to_string(event.mask) + " ms" : "");
        break;
      }
      case RealtimeEventKind::ActuatorErrorCleared:
        write(LogLevel::Info, 0, "actuator " + std::to_string(event.actuator_index) + " error cleared");
        break;
      case RealtimeEventKind::ReceiveSilence:
        hold_fault(error_code::kReceiveLost, "communication lost (no " +
                                                 frame_list(static_cast<std::uint16_t>(event.mask), hand_side_) +
                                                 receive_anomaly_suffix(event.detail) + ")");
        break;
      case RealtimeEventKind::TransmitFailure:
        hold_fault(error_code::kTransmitFailed, "CAN TX failed" + transmit_errno_suffix(event.detail));
        break;
      case RealtimeEventKind::FaultEntered: {
        const auto code = static_cast<std::uint16_t>(event.detail);
        hold_fault(code, "hand faulted (" + fault_phrase(code) + ")");
        break;
      }
      case RealtimeEventKind::HomingPhaseEntered:
        write(LogLevel::Info, 0, std::string("homing ") + homing_phase_label(static_cast<HomingPhase>(event.detail)));
        break;
      case RealtimeEventKind::HomingCompleted:
        write(LogLevel::Info, 0, "homing complete, home position established");
        break;
      case RealtimeEventKind::HomingInterrupted:
        write(LogLevel::Info, 0, "homing interrupted, no home position");
        break;
      case RealtimeEventKind::HomingFailed: {
        const auto outcome = static_cast<HomingOutcome>(event.detail);
        const std::string actuators = actuator_mask_text(event.mask);
        write(LogLevel::Warn, error_code::kHomingFailed,
              std::string("homing failed at ") + homing_phase_label(homing_failure_phase(outcome)) + ": " +
                  homing_failure_reason(outcome) + (actuators.empty() ? "" : " (actuators " + actuators + ")"));
        break;
      }
      case RealtimeEventKind::TactileBiasSet:
        write(LogLevel::Info, 0, "tactile bias set, current tactile values read as zero");
        break;
      case RealtimeEventKind::TactileBiasReset:
        write(LogLevel::Info, 0, "tactile bias reset, tactile values are raw again");
        break;
      case RealtimeEventKind::LinkSettled:
        // A status word of 0 is also what a drive still booting reports
        if (event.detail != 0) {
          write(LogLevel::Warn, 0,
                "frames not arriving: " + frame_list(static_cast<std::uint16_t>(event.detail), hand_side_));
        }
        if (event.mask != 0) {
          write(LogLevel::Warn, 0, "actuators not responding or still booting: " + actuator_mask_text(event.mask));
        }
        break;
      case RealtimeEventKind::TactileLost:
        write(LogLevel::Warn, 0,
              "tactile frames lost: " + frame_list(static_cast<std::uint16_t>(event.detail), hand_side_));
        break;
      case RealtimeEventKind::TactileRestored:
        write(LogLevel::Info, 0,
              "tactile frames arriving again: " + frame_list(static_cast<std::uint16_t>(event.detail), hand_side_));
        break;
      case RealtimeEventKind::LoopPeriodSlow:
        write(LogLevel::Warn, 0, "control loop slow: mean period " + period_text(event.detail) +
                                     " over the last second, " + std::to_string(kPeriodNanoseconds / 1000000L) +
                                     " ms expected");
        break;
      case RealtimeEventKind::LoopPeriodNormal:
        write(LogLevel::Info, 0, "control loop back on time: mean period " + period_text(event.detail));
        break;
      case RealtimeEventKind::FaultRecorded: {
        if (fault_code_ == 0) {
          const auto code = static_cast<std::uint16_t>(event.detail);
          hold_fault(code, "hand faulted (" + fault_phrase(code) + ")");
        }
        const auto listed = std::min(counted_errors_.size(), static_cast<std::size_t>(std::max(event.mask, 0)));
        const std::vector<std::string> counted(counted_errors_.begin(), counted_errors_.begin() + listed);

        // The buffer holds the latest fault, which is this one unless another followed it
        DiagnosticsSnapshot recorded{};
        write_fault(fault_diagnostics_buffer_.read(recorded)
                        ? "\n" + diagnostics_text(recorded, comms_.disabled_actuators(), counted, hand_side_)
                        : std::string());
        break;
      }
    }
  }
  const std::uint64_t dropped = event_ring_.count_dropped();
  if (dropped != count_reported_dropped_) {
    log_warn(hand_side_, std::to_string(dropped - count_reported_dropped_) +
                             " realtime events dropped (event ring full)");
    count_reported_dropped_ = dropped;
  }
}

bool HandCore::fold_repeat(const RealtimeEvent& event)
{
  const bool tactile =
      event.kind == RealtimeEventKind::TactileLost || event.kind == RealtimeEventKind::TactileRestored;
  const bool uncounted_error = ((event.kind == RealtimeEventKind::ActuatorErrorSet ||
                                 event.kind == RealtimeEventKind::ActuatorEnableLost) &&
                                event.mask == 0) ||
                               event.kind == RealtimeEventKind::TactileLost;
  const bool clear = event.kind == RealtimeEventKind::ActuatorErrorCleared ||
                     event.kind == RealtimeEventKind::TactileRestored;
  if ((!uncounted_error && !clear) || (!tactile && event.actuator_index < 0)) return false;

  RepeatWindow& window =
      tactile ? tactile_repeat_window_ : repeat_windows_[static_cast<std::size_t>(event.actuator_index)];
  const bool open = window.start != 0 && event.time - window.start < kRepeatWindowNanoseconds;
  if (uncounted_error) {
    if (open) {
      ++window.errors;
      window.last_error = event.detail;
      return true;
    }
    // This event's line opens the next window, after the old window's count
    flush_repeats(false);
    window = {event.time, 0, 0, event.detail};
    return false;
  }

  // The clear of the line that opened the window is written, the later ones are counted
  if (open && window.errors > 0) {
    ++window.clears;
    return true;
  }
  return false;
}

void HandCore::write_fault(const std::string& diagnostics)
{
  if (fault_code_ == 0) return;
  log_at(LogLevel::Critical, fault_time_, hand_side_, fault_code_, fault_text_ + diagnostics);
  fault_code_ = 0;
  fault_text_.clear();
}

void HandCore::flush_repeats(bool all)
{
  const std::int64_t now = system_nanoseconds();
  for (std::size_t i = 0; i < kActuatorCount; ++i) {
    RepeatWindow& window = repeat_windows_[i];
    if (window.start == 0 || (!all && now - window.start < kRepeatWindowNanoseconds)) continue;
    if (window.errors > 0) {
      log_warn(hand_side_, "actuator " + std::to_string(i) + " repeated within 1 s: errors " +
                               std::to_string(window.errors) + ", clears " + std::to_string(window.clears) +
                               ", last " +
                               (window.last_error == 0
                                    ? std::string("EnableLost")
                                    : actuator_error_text(static_cast<ActuatorErrorCode>(window.last_error))));
    }
    window = {};
  }
  RepeatWindow& tactile = tactile_repeat_window_;
  if (tactile.start == 0 || (!all && now - tactile.start < kRepeatWindowNanoseconds)) return;
  if (tactile.errors > 0) {
    log_warn(hand_side_, "tactile frames repeated within 1 s: lost " + std::to_string(tactile.errors) +
                             ", restored " + std::to_string(tactile.clears) + ", last " +
                             frame_list(static_cast<std::uint16_t>(tactile.last_error), hand_side_));
  }
  tactile = {};
}

// --------------------------------- Helpers ----------------------------------

namespace
{

std::string count_text(std::int32_t count, int limit)
{
  if (count <= 0) return "";
  return ", " + std::to_string(count) + " of " + std::to_string(limit);
}

std::string period_text(std::int32_t period_us)
{
  char text[32];
  std::snprintf(text, sizeof(text), "%.2f ms", static_cast<double>(period_us) / 1000.0);
  return text;
}

std::string actuator_mask_text(std::int32_t mask)
{
  std::string list;
  for (std::size_t i = 0; i < kActuatorCount; ++i) {
    if (!(mask & (1 << i))) continue;
    if (!list.empty()) list += ", ";
    list += std::to_string(i);
  }
  return list;
}

}  // namespace

}  // namespace aidin_hand2
