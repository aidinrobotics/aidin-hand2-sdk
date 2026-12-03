#include "hand_core/hand_core.hpp"

#include <time.h>

#include <cstdint>
#include <cstdio>
#include <string>
#include <system_error>

// flush_log
#include <aidin_hand2/logging/logging.hpp>

// receive_anomaly_suffix, transmit_errno_suffix, to_hex16
#include "hand_core/lifecycle/action_check.hpp"
#include "logging/log.hpp"

namespace aidin_hand2
{

namespace
{

// Not tied to the RT period, because the ring absorbs bursts
constexpr long kEventLoggingPeriodNanoseconds = 50000000L;

// One flush per second, since spdlog already flushes warn and above on its own
constexpr int kLoggingCyclesPerFlush = 20;

// Builds "<name> (0x<code>)", the name for people and the hex for the drive manual
std::string error_description(std::int32_t error_code);

// Builds "<index>, <index>" from the bitmask, empty when no bit is set
std::string actuator_mask_text(std::int32_t mask);

// Builds ", <count> of <limit>", empty for an error the policy does not count
std::string count_text(std::int32_t count, int limit);

}  // namespace

// ----------------------------- Event ring drain -----------------------------

// Turns the POD events the RT loop left in the ring into log lines
// It never touches control or comms, so falling behind only delays the log
void HandCore::run_event_logging_loop()
{
  int cycles_until_flush = kLoggingCyclesPerFlush;
  bool running = true;
  while (running) {
    // Read before the pass, so the last pass drains what the RT thread left behind
    running = event_logging_running_.load(std::memory_order_relaxed);

    // A failed pass is reported and the next one goes on, so later RT events still reach the log
    try {
      log_pending_events();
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

void HandCore::log_pending_events()
{
  RealtimeEvent event{};
  while (event_ring_.pop(event)) {
    switch (event.kind) {
      case RealtimeEventKind::ActuatorErrorSet:
        // The error mask keeps the other actuators running, so this is a warning
        log_warn(hand_side_, "actuator " + std::to_string(event.actuator_index) + " " +
                                 error_description(event.detail) + count_text(event.mask, kErrorLimit));
        break;
      case RealtimeEventKind::ActuatorEnableLost:
        log_warn(hand_side_, "actuator " + std::to_string(event.actuator_index) + " EnableLost" +
                                 count_text(event.mask, kErrorLimit));
        break;
      case RealtimeEventKind::ErrorLimitReached: {
        // The actuator lines follow, and the block is written with the last of them
        count_limit_lines_ = 0;
        for (std::size_t i = 0; i < kActuatorCount; ++i) {
          if (event.mask & (1 << i)) ++count_limit_lines_;
        }
        const std::string limit = std::to_string(kErrorLimit);
        last_limit_text_ = "actuator error limit reached (" + limit + " of " + limit + "), " +
                           std::to_string(count_limit_lines_) +
                           (count_limit_lines_ == 1 ? " actuator in error:" : " actuators in error:");
        if (count_limit_lines_ == 0) log_critical(hand_side_, error_code::kErrorLimitReached, last_limit_text_);
        break;
      }
      case RealtimeEventKind::ErrorLimitActuator:
        last_limit_text_ += "\nactuator " + std::to_string(event.actuator_index) + " " +
                            (event.detail == 0 ? std::string("EnableLost") : error_description(event.detail));
        if (--count_limit_lines_ == 0) log_critical(hand_side_, error_code::kErrorLimitReached, last_limit_text_);
        break;
      case RealtimeEventKind::ActuatorErrorCleared:
        log_info(hand_side_, "actuator " + std::to_string(event.actuator_index) + " error cleared");
        break;
      case RealtimeEventKind::ReceiveSilence:
        log_critical(hand_side_, error_code::kReceiveLost,
                     "communication lost (no " + frame_list(static_cast<std::uint16_t>(event.mask)) +
                         receive_anomaly_suffix(event.detail) + ")");
        break;
      case RealtimeEventKind::TransmitFailure:
        log_critical(hand_side_, error_code::kTransmitFailed,
                     "CAN TX failed" + transmit_errno_suffix(event.detail));
        break;
      case RealtimeEventKind::ControlLoopFailure:
        // The exception text cannot travel as POD, so the dying thread logs it itself
        break;
      case RealtimeEventKind::FaultEntered: {
        const auto code = static_cast<std::uint16_t>(event.detail);
        log_critical(hand_side_, code, "hand faulted (" + fault_phrase(code) + ")");
        break;
      }
      case RealtimeEventKind::HomingPhaseEntered:
        log_info(hand_side_, std::string("homing ") + homing_phase_label(static_cast<HomingPhase>(event.detail)));
        break;
      case RealtimeEventKind::HomingCompleted:
        log_info(hand_side_, "homing complete, home position established");
        break;
      case RealtimeEventKind::HomingInterrupted:
        log_info(hand_side_, "homing interrupted, no home position");
        break;
      case RealtimeEventKind::HomingFailed:
        // Index -1 is the whole hand, index 0 and up is one actuator's status word
        if (event.actuator_index >= 0) {
          log_debug(hand_side_, "homing failed: actuator " +
                    std::to_string(event.actuator_index) + " status " +
                    to_hex16(static_cast<std::uint16_t>(event.detail)));
        } else {
          const auto outcome = static_cast<HomingOutcome>(event.detail);
          const std::string actuators = actuator_mask_text(event.mask);
          log_warn(hand_side_, error_code::kHomingFailed,
                   std::string("homing failed at ") + homing_phase_label(homing_failure_phase(outcome)) +
                       ": " + homing_failure_reason(outcome) +
                       (actuators.empty() ? "" : " (actuators " + actuators + ")"));
        }
        break;
      case RealtimeEventKind::TactileBiasSet:
        log_info(hand_side_, "tactile bias set, current tactile values read as zero");
        break;
      case RealtimeEventKind::TactileBiasReset:
        log_info(hand_side_, "tactile bias reset, tactile values are raw again");
        break;
      case RealtimeEventKind::LinkSettled:
        // A status word of 0 is also what a drive still booting reports
        if (event.detail != 0) {
          log_warn(hand_side_, "frames not arriving: " + frame_list(static_cast<std::uint16_t>(event.detail)));
        }
        if (event.mask != 0) {
          log_warn(hand_side_, "actuators not responding or still booting: " + actuator_mask_text(event.mask));
        }
        break;
    }
  }
  const std::uint64_t dropped = event_ring_.count_dropped();
  if (dropped != count_reported_dropped_) {
    log_warn(hand_side_, std::to_string(dropped - count_reported_dropped_) +
                             " realtime events dropped (event ring full)");
    count_reported_dropped_ = dropped;
  }
}

// --------------------------------- Helpers ----------------------------------

namespace
{

std::string error_description(std::int32_t error_code)
{
  char hex_text[8];
  std::snprintf(hex_text, sizeof(hex_text), "0x%04X", static_cast<unsigned>(error_code) & 0xFFFFu);
  return std::string(to_string(static_cast<ActuatorErrorCode>(error_code))) + " (" + hex_text + ")";
}

std::string count_text(std::int32_t count, int limit)
{
  if (count <= 0) return "";
  return ", " + std::to_string(count) + " of " + std::to_string(limit);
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
