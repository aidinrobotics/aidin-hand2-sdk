#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include <aidin_hand2/types/config.hpp>
#include <aidin_hand2/types/description.hpp>
#include <aidin_hand2/types/diagnostics.hpp>
#include <aidin_hand2/types/state.hpp>

#include "hand_core/comms/canfd/protocol.hpp"
#include "hand_core/comms/canfd/transport.hpp"
#include "hand_core/comms/state_machine/homing_sequence.hpp"
#include "hand_core/comms/tick_sync.hpp"
#include "types/hand_snapshot.hpp"
#include "types/status.hpp"

namespace aidin_hand2
{

// What write() puts in the control word
enum class TransmitMode {
  // The enable ladder, or the homing sequence while it runs
  Control,

  // Quick stop to every actuator, cancelling a running homing
  QuickStop,

  // The ladder's fault reset to a faulted actuator, Shutdown to the rest
  ClearError
};

// Owns the Transport that moves frames and the Protocol that gives them meaning
// It activates the communication, while HandCore owns the typed commands and the loop
class HandComms {
 public:
  // -------------------------------- Lifetime --------------------------------

  // actuator_count bounds disabled_actuators, an index outside it dropped with a warning
  HandComms(HandConfig config, std::size_t actuator_count);
  ~HandComms();

  HandComms(const HandComms&) = delete;
  HandComms& operator=(const HandComms&) = delete;
  HandComms(HandComms&&) = delete;
  HandComms& operator=(HandComms&&) = delete;

  // ----------------------------- Communication ------------------------------

  // Makes frames flow without enabling any drive, resolving "auto" first (blocking)
  // Fails when another master is commanding the hand, and stays inactive on any failure
  [[nodiscard]] Status activate();

  // Safe to call repeatedly
  void deactivate() noexcept;

  // The interface actually activated, which after an "auto" scan is the resolved canX
  [[nodiscard]] const std::string& interface_name() const noexcept { return config_.interface_name; }

  // Actuators in config_.disabled_actuators, each counted once
  [[nodiscard]] std::size_t disabled_actuator_count() const noexcept;

  // config_.disabled_actuators as a per-actuator mask, fixed after construction
  [[nodiscard]] const std::array<bool, kActuatorCount>& disabled_actuators() const noexcept
  {
    return actuator_disabled_;
  }

  // -------------------------------- RT path ---------------------------------

  // Called every cycle, these never allocate and report a failure as a plain false

  // Starts the homing sequence, which write() then drives, false while not active
  [[nodiscard]] bool start_homing();

  // Drains RX, decodes it and fills the observation, false while not active
  [[nodiscard]] bool read(HandSnapshot& hand_state, ActuatorStatus& actuator_status);

  // The control word comes from the internal state machine in the given mode
  // False while not active or when a send failed, last_transmit_errno() saying why
  // Each call is one cycle of the transmit window, which counts it when every frame due went out
  // The control word is due only while it changes or a drive has not reached its state
  [[nodiscard]] bool write(const canfd::CommandFrames& command_frames,
                           TransmitMode mode = TransmitMode::Control);

  // Puts the command back to Inactive, for a cycle that does not call write()
  void reset_transmit_tracker() noexcept;

  // Whether write() has been called and nothing went out for more than loss_cycles calls
  [[nodiscard]] bool transmit_lost(std::uint32_t loss_cycles) const noexcept;

  // Whether every enabled actuator reached quick stop, which is what stop() waits on
  [[nodiscard]] bool quick_stop_attained() const noexcept;

  // Whether this actuator still has to confirm the quick stop
  [[nodiscard]] bool quick_stop_pending(std::size_t actuator_index) const noexcept;

  // Whether the enable settled, as status_word::enable_settled() defines it
  [[nodiscard]] bool drives_enabled() const noexcept;

  // Frames that arrived at least once in this session, bit i is canfd::StateFrame i
  [[nodiscard]] std::uint16_t frames_seen() const noexcept { return frames_seen_; }

  // Frames seen before that have now been silent for more than loss_cycles read() calls,
  // 0x124 (the status words) for more than status_word_loss_cycles
  [[nodiscard]] std::uint16_t frames_lost(std::uint32_t loss_cycles, std::uint32_t status_word_loss_cycles) const noexcept;

  // Per frame and for the command, the status and the ms between the last two arrivals or sends
  // loss_cycles and status_word_loss_cycles as in frames_lost()
  void fill_comms_health(CommsHealthSnapshot& health, std::uint32_t loss_cycles,
                         std::uint32_t status_word_loss_cycles) const noexcept;

  // ConflictingCommand once another master's command arrived this session, else Decoded
  [[nodiscard]] canfd::DecodeResult last_receive_anomaly() const noexcept { return last_receive_anomaly_; }

  // read() calls since another master's command last arrived, 0 = in the last read()
  // UINT32_MAX while none has arrived this session
  [[nodiscard]] std::uint32_t cycles_since_conflicting_command() const noexcept
  {
    return cycles_since_conflicting_command_;
  }

  // errno of the last failed TX, 0 when none failed or the cause is unknown
  [[nodiscard]] int last_transmit_errno() const noexcept { return last_transmit_errno_; }

  // The hand tick as read() saw it, which the loop schedules its wakeups from
  [[nodiscard]] TickSync& tick_sync() noexcept { return tick_sync_; }
  [[nodiscard]] const TickSync& tick_sync() const noexcept { return tick_sync_; }

  // --------------------------------- Homing ---------------------------------

  // True from start_homing() until the sequence ends or is cancelled
  [[nodiscard]] bool is_homing() const noexcept;

  // Why it ended, and how far it had got
  [[nodiscard]] HomingOutcome last_homing_outcome() const noexcept;
  [[nodiscard]] HomingPhase homing_phase() const noexcept;

  // Actuators that caused the last failure, all false on success
  [[nodiscard]] const std::array<bool, kActuatorCount>& last_homing_failed_actuators() const noexcept;

  // Phase the last failure happened in
  [[nodiscard]] HomingPhase last_homing_failure_phase() const noexcept;

 private:
  // ------------------------------ Link tracker ------------------------------

  // The loss count and the last interval, for one frame or for the command
  class LinkTracker {
   public:
    // Starts the loss count without an event, a no-op once started
    void arm() noexcept;

    // One call passes
    void advance() noexcept;

    // An event at time_ns, on one clock per tracker
    void record(std::int64_t time_ns) noexcept;

    // As before arm() or the first event
    void reset() noexcept;

    // Started and without an event for more than loss_cycles calls
    [[nodiscard]] bool lost(std::uint32_t loss_cycles) const noexcept;

    [[nodiscard]] CommsStatus status(std::uint32_t loss_cycles) const noexcept;

    // ms between the last two events, NaN unless Ok with two events seen
    [[nodiscard]] float interval_ms(std::uint32_t loss_cycles) const noexcept;

   private:
    // The last event's time, and the gap to the one before it, -1 before two events
    std::int64_t last_ns_{0};
    std::int64_t interval_ns_{-1};

    // Calls since the last event or arm(), reset to 0 by an event
    std::uint32_t cycles_since_{0};

    bool armed_{false};
    bool seen_{false};
  };

  // -------------------------------- Internal --------------------------------

  // Guards start_homing, read and write
  [[nodiscard]] bool is_active() const noexcept { return transport_.is_open(); }

  // Pins config_.interface_name to the first CAN interface that decodes this side's frames
  // E308 when there is no CAN interface, E309 when none decodes
  [[nodiscard]] Status discover_interface();

  // Resets the frame's age and records its kernel receive time
  void record_arrival(canfd::StateFrame frame, std::int64_t received_ns) noexcept;

  // Ages every receive tracker by one cycle, once per cycle before its arrivals are recorded
  void advance_receive_trackers() noexcept;

  // Drains the RX queue into rx_frames_
  void drain_receive_queue();

  // ------------------------------- Variables --------------------------------

  HandConfig config_;

  // config_.disabled_actuators spread into a per-actuator lookup, fixed after construction
  // A disabled actuator is never enabled, never reported as faulted and never homed
  std::array<bool, kActuatorCount> actuator_disabled_{};

  canfd::Protocol protocol_;
  canfd::Transport transport_;
  canfd::TxFrames tx_frames_{};

  // Latest decode, which is what the control word state machine reads
  canfd::StateFrames rx_frames_{};

  // Control word per actuator last sent, needed for the fault reset rising edge and to skip a repeat
  std::array<std::uint16_t, kActuatorCount> last_control_word_{};

  // Seen with bit5 high, before which a bit5 low does not count as quick stop reached
  std::array<bool, kActuatorCount> quick_stop_seen_high_{};

  HomingSequence homing_;

  // Per state frame, its arrivals over the read() calls, on CLOCK_REALTIME
  std::array<LinkTracker, canfd::kStateFrameCount> receive_trackers_{};

  // The sends that went out over the write() calls, armed by the first write(), on steady_clock
  LinkTracker transmit_tracker_{};

  // Bit i is canfd::StateFrame i
  std::uint16_t frames_seen_{0};

  canfd::DecodeResult last_receive_anomaly_{canfd::DecodeResult::Decoded};
  std::uint32_t cycles_since_conflicting_command_{UINT32_MAX};
  int last_transmit_errno_{0};

  // Fed by read() with each 0x121 arrival
  TickSync tick_sync_{};

};

}  // namespace aidin_hand2
