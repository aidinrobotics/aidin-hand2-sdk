#include "hand_core/comms/canfd/protocol.hpp"

#include <algorithm>
#include <cstddef>
#include <cstring>

#include "hand_core/comms/state_machine/cia402.hpp"  // status_word::is_operation_enabled

namespace aidin_hand2::canfd
{

static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__,
              "canfd serdes assumes a little-endian host");

namespace
{

// Little-endian scalar access by memcpy, safe at any alignment of canfd_frame::data
std::int32_t  read_int32 (const std::uint8_t* b) { std::int32_t  v; std::memcpy(&v, b, sizeof v); return v; }
std::int16_t  read_int16 (const std::uint8_t* b) { std::int16_t  v; std::memcpy(&v, b, sizeof v); return v; }
std::uint16_t read_uint16(const std::uint8_t* b) { std::uint16_t v; std::memcpy(&v, b, sizeof v); return v; }
void write_int32 (std::uint8_t* b, std::int32_t  v) { std::memcpy(b, &v, sizeof v); }
void write_int16 (std::uint8_t* b, std::int16_t  v) { std::memcpy(b, &v, sizeof v); }
void write_uint16(std::uint8_t* b, std::uint16_t v) { std::memcpy(b, &v, sizeof v); }

// N packed values starting at b, slot i to index i
template <std::size_t N>
void read_int32_array(std::array<std::int32_t, N>& out, const std::uint8_t* b) {
  for (std::size_t i = 0; i < N; ++i) out[i] = read_int32(b + i * 4);
}
template <std::size_t N>
void read_int16_array(std::array<std::int16_t, N>& out, const std::uint8_t* b) {
  for (std::size_t i = 0; i < N; ++i) out[i] = read_int16(b + i * 2);
}
template <std::size_t N>
void read_uint16_array(std::array<std::uint16_t, N>& out, const std::uint8_t* b) {
  for (std::size_t i = 0; i < N; ++i) out[i] = read_uint16(b + i * 2);
}
template <std::size_t N>
void write_int32_array(std::uint8_t* b, const std::array<std::int32_t, N>& v) {
  for (std::size_t i = 0; i < N; ++i) write_int32(b + i * 4, v[i]);
}
template <std::size_t N>
void write_int16_array(std::uint8_t* b, const std::array<std::int16_t, N>& v) {
  for (std::size_t i = 0; i < N; ++i) write_int16(b + i * 2, v[i]);
}
template <std::size_t N>
void write_uint16_array(std::uint8_t* b, const std::array<std::uint16_t, N>& v) {
  for (std::size_t i = 0; i < N; ++i) write_uint16(b + i * 2, v[i]);
}
template <std::size_t N>
void write_int8_array(std::uint8_t* b, const std::array<std::int8_t, N>& v) {
  for (std::size_t i = 0; i < N; ++i) b[i] = static_cast<std::uint8_t>(v[i]);
}

// Minimum payload the protocol promises for each state frame, in bytes
// decode rejects a shorter payload, never a longer one padded to a valid DLC
constexpr std::size_t kLenPosition = kActuatorCount * sizeof(std::int32_t);
constexpr std::size_t kLenVelocity = kActuatorCount * sizeof(std::int32_t);
constexpr std::size_t kLenCurrent  = kActuatorCount * sizeof(std::int16_t);
constexpr std::size_t kLenStatus   = 2 * kActuatorCount * sizeof(std::uint16_t);
constexpr std::size_t kLenFinger   = kTactileTaxelsPerFinger * sizeof(std::uint16_t);
constexpr std::size_t kLenPalmUp   = kPalm1UpperCount * sizeof(std::uint16_t);
constexpr std::size_t kLenPalmLow  = kPalm1LowerCount * sizeof(std::uint16_t);
constexpr std::size_t kLenPalm2    = kPalm2Count * sizeof(std::uint16_t);

// CAN ids of each side
constexpr HandCanIds kLeftCanIds{
  // State, hand to host
  .state_position    = 0x221,
  .state_velocity    = 0x222,
  .state_current     = 0x223,
  .state_status_word = 0x224,
  // Tactile, hand to host, fingers in thumb, index, middle, ring, baby order
  .tactile_finger     = {0x231, 0x232, 0x233, 0x234, 0x235},
  .tactile_palm1_upper = 0x236,
  .tactile_palm1_lower = 0x237,
  .tactile_palm2       = 0x238,
  // Command, host to hand
  .cmd_target_position   = 0x211,
  .cmd_target_effort     = 0x212,
  .cmd_control_word      = 0x213,
  .cmd_mode_of_operation = 0x214,
};

constexpr HandCanIds kRightCanIds{
  .state_position    = 0x121,
  .state_velocity    = 0x122,
  .state_current     = 0x123,
  .state_status_word = 0x124,
  .tactile_finger     = {0x131, 0x132, 0x133, 0x134, 0x135},
  .tactile_palm1_upper = 0x136,
  .tactile_palm1_lower = 0x137,
  .tactile_palm2       = 0x138,
  .cmd_target_position   = 0x111,
  .cmd_target_effort     = 0x112,
  .cmd_control_word      = 0x113,
  .cmd_mode_of_operation = 0x114,
};

const HandCanIds& hand_can_ids(HandSide side)
{
  return (side == HandSide::Left) ? kLeftCanIds : kRightCanIds;
}

}  // namespace

std::uint32_t state_id(HandSide side, StateFrame frame) noexcept
{
  const HandCanIds& ids = hand_can_ids(side);
  switch (frame) {
    case StateFrame::Position: return ids.state_position;
    case StateFrame::Velocity: return ids.state_velocity;
    case StateFrame::Current: return ids.state_current;
    case StateFrame::StatusWord: return ids.state_status_word;
    case StateFrame::Thumb: return ids.tactile_finger[0];
    case StateFrame::Index: return ids.tactile_finger[1];
    case StateFrame::Middle: return ids.tactile_finger[2];
    case StateFrame::Ring: return ids.tactile_finger[3];
    case StateFrame::Baby: return ids.tactile_finger[4];
    case StateFrame::Palm1Upper: return ids.tactile_palm1_upper;
    case StateFrame::Palm1Lower: return ids.tactile_palm1_lower;
    case StateFrame::Palm2: return ids.tactile_palm2;
  }
  return 0;
}

Protocol::Protocol(HandSide side)
: ids_(hand_can_ids(side))
{
}

// --------------------------------- Protocol ---------------------------------

std::vector<can_filter> Protocol::rx_filters() const
{
  return {
    {ids_.state_position,    CAN_SFF_MASK},
    {ids_.state_velocity,    CAN_SFF_MASK},
    {ids_.state_current,     CAN_SFF_MASK},
    {ids_.state_status_word, CAN_SFF_MASK},
    {ids_.tactile_finger[0], CAN_SFF_MASK},
    {ids_.tactile_finger[1], CAN_SFF_MASK},
    {ids_.tactile_finger[2], CAN_SFF_MASK},
    {ids_.tactile_finger[3], CAN_SFF_MASK},
    {ids_.tactile_finger[4], CAN_SFF_MASK},
    {ids_.tactile_palm1_upper, CAN_SFF_MASK},
    {ids_.tactile_palm1_lower, CAN_SFF_MASK},
    {ids_.tactile_palm2,       CAN_SFF_MASK},
    // Command ids, received only from another program commanding the hand
    {ids_.cmd_target_position,   CAN_SFF_MASK},
    {ids_.cmd_target_effort,     CAN_SFF_MASK},
    {ids_.cmd_control_word,      CAN_SFF_MASK},
    {ids_.cmd_mode_of_operation, CAN_SFF_MASK},
  };
}

void Protocol::init_tx(TxFrames& tx) const
{
  // Every TX frame needs CANFD_BRS
  tx = TxFrames{};
  tx.target_position.can_id   = ids_.cmd_target_position;   tx.target_position.len   = 64; tx.target_position.flags   = CANFD_BRS;
  tx.target_effort.can_id     = ids_.cmd_target_effort;     tx.target_effort.len     = 64; tx.target_effort.flags     = CANFD_BRS;
  tx.control_word.can_id      = ids_.cmd_control_word;      tx.control_word.len      = 32; tx.control_word.flags      = CANFD_BRS;
  tx.mode_of_operation.can_id = ids_.cmd_mode_of_operation; tx.mode_of_operation.len = 16; tx.mode_of_operation.flags = CANFD_BRS;
}

DecodeResult Protocol::decode(const canfd_frame& rx, StateFrames& frames) const
{
  StateFrame frame{};
  return decode(rx, frames, frame);
}

DecodeResult Protocol::decode(const canfd_frame& rx, StateFrames& frames, StateFrame& frame) const
{
  if (rx.can_id & CAN_ERR_FLAG) {
    return DecodeResult::Error;
  }
  const std::uint32_t id = rx.can_id & CAN_EFF_MASK;

  // A short payload means the firmware and SDK disagree on the layout
  if (id == ids_.state_position) {
    if (rx.len < kLenPosition) return DecodeResult::LengthError;
    read_int32_array(frames.actual_position, rx.data);
    frame = StateFrame::Position;
  } else if (id == ids_.state_velocity) {
    if (rx.len < kLenVelocity) return DecodeResult::LengthError;
    read_int32_array(frames.actual_velocity, rx.data);
    frame = StateFrame::Velocity;
  } else if (id == ids_.state_current) {
    if (rx.len < kLenCurrent) return DecodeResult::LengthError;
    read_int16_array(frames.actual_current, rx.data);
    frame = StateFrame::Current;
  } else if (id == ids_.state_status_word) {
    // Status words in bytes 0-31, error codes in bytes 32-63
    if (rx.len < kLenStatus) return DecodeResult::LengthError;
    read_uint16_array(frames.status_word, rx.data);
    read_uint16_array(frames.error_code,  rx.data + 32);
    frame = StateFrame::StatusWord;
  } else if (id == ids_.tactile_finger[0]) {
    if (rx.len < kLenFinger) return DecodeResult::LengthError;
    read_uint16_array(frames.tactile_thumb, rx.data);
    frame = StateFrame::Thumb;
  } else if (id == ids_.tactile_finger[1]) {
    if (rx.len < kLenFinger) return DecodeResult::LengthError;
    read_uint16_array(frames.tactile_index, rx.data);
    frame = StateFrame::Index;
  } else if (id == ids_.tactile_finger[2]) {
    if (rx.len < kLenFinger) return DecodeResult::LengthError;
    read_uint16_array(frames.tactile_middle, rx.data);
    frame = StateFrame::Middle;
  } else if (id == ids_.tactile_finger[3]) {
    if (rx.len < kLenFinger) return DecodeResult::LengthError;
    read_uint16_array(frames.tactile_ring, rx.data);
    frame = StateFrame::Ring;
  } else if (id == ids_.tactile_finger[4]) {
    if (rx.len < kLenFinger) return DecodeResult::LengthError;
    read_uint16_array(frames.tactile_baby, rx.data);
    frame = StateFrame::Baby;
  } else if (id == ids_.tactile_palm1_upper) {
    if (rx.len < kLenPalmUp) return DecodeResult::LengthError;
    read_uint16_array(frames.palm1_upper, rx.data);
    frame = StateFrame::Palm1Upper;
  } else if (id == ids_.tactile_palm1_lower) {
    if (rx.len < kLenPalmLow) return DecodeResult::LengthError;
    read_uint16_array(frames.palm1_lower, rx.data);
    frame = StateFrame::Palm1Lower;
  } else if (id == ids_.tactile_palm2) {
    if (rx.len < kLenPalm2) return DecodeResult::LengthError;
    read_uint16_array(frames.palm2, rx.data);
    frame = StateFrame::Palm2;
  } else if (id == ids_.cmd_target_position || id == ids_.cmd_target_effort ||
             id == ids_.cmd_control_word || id == ids_.cmd_mode_of_operation) {
    return DecodeResult::ConflictingCommand;
  } else {
    return DecodeResult::Unknown;
  }
  return DecodeResult::Decoded;
}

void Protocol::encode(const CommandFrames& frames, TxFrames& tx) const
{
  write_int32_array(tx.target_position.data, frames.target_position);
  // Target effort in bytes 0-31, max effort in bytes 32-63
  write_int16_array(tx.target_effort.data,      frames.target_effort);
  write_int16_array(tx.target_effort.data + 32, frames.max_effort);
  write_uint16_array(tx.control_word.data,      frames.control_word);
  write_int8_array  (tx.mode_of_operation.data, frames.mode_of_operation);
}

void Protocol::frames_to_hand_state(const StateFrames& frames, HandSnapshot& state) const
{
  auto& act = state.actuators;
  act.position_count = frames.actual_position;
  act.velocity_rpm   = frames.actual_velocity;
  act.current_mA     = frames.actual_current;

  // Every taxel in one run, each widened from uint16 to int32
  auto taxel = state.tactile.values.begin();
  taxel = std::copy(frames.tactile_thumb.begin(),  frames.tactile_thumb.end(),  taxel);
  taxel = std::copy(frames.tactile_index.begin(),  frames.tactile_index.end(),  taxel);
  taxel = std::copy(frames.tactile_middle.begin(), frames.tactile_middle.end(), taxel);
  taxel = std::copy(frames.tactile_ring.begin(),   frames.tactile_ring.end(),   taxel);
  taxel = std::copy(frames.tactile_baby.begin(),   frames.tactile_baby.end(),   taxel);
  taxel = std::copy(frames.palm1_upper.begin(),    frames.palm1_upper.end(),    taxel);
  taxel = std::copy(frames.palm1_lower.begin(),    frames.palm1_lower.end(),    taxel);
  std::copy(frames.palm2.begin(), frames.palm2.end(), taxel);
}

void Protocol::frames_to_actuator_status(const StateFrames& frames, ActuatorStatus& status) const
{
  for (std::size_t i = 0; i < kActuatorCount; ++i) {
    status.enabled[i]    = status_word::is_operation_enabled(frames.status_word[i]);
    status.error_code[i] = static_cast<ActuatorErrorCode>(frames.error_code[i]);
    status.silent[i]     = frames.actual_position[i] == 0 && frames.actual_velocity[i] == 0 &&
                           frames.actual_current[i] == 0 && frames.status_word[i] == 0 &&
                           frames.error_code[i] == 0;
  }
}

}  // namespace aidin_hand2::canfd
