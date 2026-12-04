#pragma once

#include <linux/can.h>

#include <array>
#include <cstdint>
#include <vector>

#include <aidin_hand2/types/config.hpp>
#include <aidin_hand2/types/description.hpp>
#include <aidin_hand2/types/state.hpp>

#include "types/actuator_status.hpp"
#include "types/hand_snapshot.hpp"

// This hand's CAN rules: it gives meaning to the frames transport moved, and builds the ones to send
//   RX: canfd_frame --decode--> StateFrames --frames_to_hand_state--> HandSnapshot
//   TX: command --(command_to_frames)--> CommandFrames --encode--> TxFrames --> bus
// One object holds the left and right CAN ids and the payload endianness and scaling
// Wire slot order is SDK actuator order, so decode and encode gather and scatter in sequence

namespace aidin_hand2::canfd
{

// -------------------------------- Constants ---------------------------------

// CiA402 mode_of_operation values
namespace mode_of_operation
{
constexpr std::int8_t kHoming = 6;

// Cyclic Synchronous Position
constexpr std::int8_t kCSP    = 8;

// Cyclic Synchronous Torque
constexpr std::int8_t kCST    = 10;
}  // namespace mode_of_operation

// --------------------------------- Signals ----------------------------------

// Decoded from what the hand sends, actuator arrays in SDK index order
struct StateFrames {
  std::array<std::int32_t,  kActuatorCount> actual_position{};
  std::array<std::int32_t,  kActuatorCount> actual_velocity{};
  std::array<std::int16_t,  kActuatorCount> actual_current{};
  std::array<std::uint16_t, kActuatorCount> status_word{};
  std::array<std::uint16_t, kActuatorCount> error_code{};

  std::array<std::uint16_t, kTactileTaxelsPerFinger> tactile_thumb{};
  std::array<std::uint16_t, kTactileTaxelsPerFinger> tactile_index{};
  std::array<std::uint16_t, kTactileTaxelsPerFinger> tactile_middle{};
  std::array<std::uint16_t, kTactileTaxelsPerFinger> tactile_ring{};
  std::array<std::uint16_t, kTactileTaxelsPerFinger> tactile_baby{};

  std::array<std::uint16_t, kPalm1UpperCount> palm1_upper{};
  std::array<std::uint16_t, kPalm1LowerCount> palm1_lower{};
  std::array<std::uint16_t, kPalm2Count>      palm2{};
};

// What the host will send, actuator arrays in SDK index order
// target_effort is TargetTorque in the firmware
struct CommandFrames {
  std::array<std::int32_t,  kActuatorCount> target_position{};
  std::array<std::int16_t,  kActuatorCount> target_effort{};
  std::array<std::int16_t,  kActuatorCount> max_effort{};
  std::array<std::uint16_t, kActuatorCount> control_word{};
  std::array<std::int8_t,   kActuatorCount> mode_of_operation{};
  std::array<std::int8_t,   kActuatorCount> homing_method{};
};

// The five CAN-FD frames actually sent, their headers set once by init_tx
struct TxFrames {
  canfd_frame target_position{};
  canfd_frame target_effort{};
  canfd_frame control_word{};
  canfd_frame mode_of_operation{};
  canfd_frame homing_method{};
};

// --------------------------------- Protocol ---------------------------------

// ConflictingCommand means another program is commanding the same hand, since a command id
// only ever travels host to hand and a sender does not receive its own frames
enum class DecodeResult : int {
  Unknown            = 0,
  Decoded            = 1,
  ConflictingCommand = 2,

  // CAN_ERR_FLAG, such as bus-off
  Error              = -1,

  // A known id whose payload is shorter than the protocol says
  LengthError        = -2,
};

// The 12 frames the hand sends, also the bit order of a frame mask
enum class StateFrame : std::uint8_t {
  Position,
  Velocity,
  Current,
  StatusWord,
  Thumb,
  Index,
  Middle,
  Ring,
  Baby,
  Palm1Upper,
  Palm1Lower,
  Palm2,
};

constexpr std::size_t kStateFrameCount = 12;

// The diagnostics snapshot keeps one link health value per frame
static_assert(kStateFrameCount == kFrameCapacity);

// Frame masks, bit i is StateFrame i
constexpr std::uint16_t kHandFrameMask    = 0x000F;
constexpr std::uint16_t kTactileFrameMask = 0x0FF0;

// StateFrame name, the same as its HandDescription::frame_names entry
[[nodiscard]] constexpr const char* to_string(StateFrame frame) noexcept
{
  switch (frame) {
    case StateFrame::Position: return "position";
    case StateFrame::Velocity: return "velocity";
    case StateFrame::Current: return "current";
    case StateFrame::StatusWord: return "status_word";
    case StateFrame::Thumb: return "thumb";
    case StateFrame::Index: return "index";
    case StateFrame::Middle: return "middle";
    case StateFrame::Ring: return "ring";
    case StateFrame::Baby: return "baby";
    case StateFrame::Palm1Upper: return "palm1_upper";
    case StateFrame::Palm1Lower: return "palm1_lower";
    case StateFrame::Palm2: return "palm2";
  }
  return "unknown";
}

// Computed once per side in the Protocol constructor
struct HandCanIds {
  std::uint32_t state_position;
  std::uint32_t state_velocity;
  std::uint32_t state_current;
  std::uint32_t state_status_word;
  std::array<std::uint32_t, kFingerCount> tactile_finger;
  std::uint32_t tactile_palm1_upper;
  std::uint32_t tactile_palm1_lower;
  std::uint32_t tactile_palm2;

  std::uint32_t cmd_target_position;
  std::uint32_t cmd_target_effort;
  std::uint32_t cmd_control_word;
  std::uint32_t cmd_mode_of_operation;
  std::uint32_t cmd_homing_method;
};

class Protocol {
 public:
  explicit Protocol(HandSide side);

  // The 12 state ids plus the 5 command ids, the latter to notice a second master
  [[nodiscard]] std::vector<can_filter> rx_filters() const;

  // Sets the five TX frame headers, once after open
  void init_tx(TxFrames& tx) const;

  // Frame to signal, and which state frame it was when Decoded
  DecodeResult decode(const canfd_frame& rx, StateFrames& frames, StateFrame& frame) const;
  DecodeResult decode(const canfd_frame& rx, StateFrames& frames) const;

  // Signal to frame payload
  void encode(const CommandFrames& frames, TxFrames& tx) const;

  // Signal to observation
  void frames_to_hand_state(const StateFrames& frames, HandSnapshot& state) const;

  // Signal to per-actuator enable and error code
  void frames_to_actuator_status(const StateFrames& frames, ActuatorStatus& status) const;

 private:
  // Cached, so decode and encode do not rebuild them every cycle
  HandCanIds ids_;
};

}  // namespace aidin_hand2::canfd
