// Purpose: the public Protocol contract that byte_order_test does not cover, black box
//   1) decode() result classes: Unknown, LengthError, ConflictingCommand, Error, Decoded
//      (velocity INT32, current INT16, tactile finger, palm upper, lower and palm2)
//   2) frames_to_hand_state(): the five finger tactile mapping and the index arithmetic that
//      flattens the three palm pads into 58 cells
//   3) frames_to_actuator_status(): the status word enabled mask, error_code to ActuatorErrorCode,
//      and silent only for a slot that is 0 throughout
//   4) HandSide::Right: a left ID is Unknown and a right ID Decoded, the IDs chosen per side
//   5) decode() names the state frame it decoded, in the order of the frame masks
// The LE encode and decode round trip of byte_order_test (position, status word, effort) is not
// repeated

#include <linux/can.h>

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include <aidin_hand2/types/diagnostics.hpp>  // ActuatorErrorCode
#include "types/hand_snapshot.hpp"

#include "hand_core/comms/canfd/protocol.hpp"
#include "types/actuator_status.hpp"

namespace
{

int g_failures = 0;

void check(bool ok, const char* what)
{
  if (!ok) {
    std::printf("FAIL: %s\n", what);
    ++g_failures;
  }
}

using namespace aidin_hand2;
using namespace aidin_hand2::canfd;

// LE16 oracle independent of the library memcpy, for filling payloads by hand
void put_le16(std::uint8_t* b, std::uint16_t v)
{
  b[0] = std::uint8_t(v);
  b[1] = std::uint8_t(v >> 8);
}
void put_le32(std::uint8_t* b, std::int32_t s)
{
  const std::uint32_t v = static_cast<std::uint32_t>(s);
  b[0] = std::uint8_t(v);
  b[1] = std::uint8_t(v >> 8);
  b[2] = std::uint8_t(v >> 16);
  b[3] = std::uint8_t(v >> 24);
}

// A frame with only can_id and len set
canfd_frame make_frame(std::uint32_t can_id, std::uint8_t len)
{
  canfd_frame rx{};
  rx.can_id = can_id;
  rx.len = len;
  return rx;
}

// 1) decode() result classes
void test_decode_classification()
{
  Protocol protocol(HandSide::Left);
  // rx_filters order (protocol.cpp): [0] position, [1] velocity, [2] current, [3] status_word,
  //   [4..8] finger0..4, [9] palm_upper, [10] palm_lower, [11] palm2, [12..16] the 5 commands
  const auto f = protocol.rx_filters();
  check(f.size() == 17, "rx_filters: 12 state + 5 command = 17 ids");

  StateFrames sf{};

  // Unknown: a can_id outside this hand's ID set
  {
    auto rx = make_frame(0x7A5, 64);
    check(protocol.decode(rx, sf) == DecodeResult::Unknown, "decode: unknown can_id -> Unknown");
  }

  // Error: CAN_ERR_FLAG wins over the can_id match, even on top of a state ID
  {
    auto rx = make_frame(f[0].can_id | CAN_ERR_FLAG, 64);
    check(protocol.decode(rx, sf) == DecodeResult::Error, "decode: CAN_ERR_FLAG -> Error");
  }

  // LengthError: a known state ID with a payload shorter than the minimum
  {
    // position needs INT32 x 16 = 64 B, 63 B is short
    auto rx = make_frame(f[0].can_id, 63);
    check(protocol.decode(rx, sf) == DecodeResult::LengthError, "decode: short position -> LengthError");
    // current needs INT16 x 16 = 32 B, 31 B is short
    auto rx2 = make_frame(f[2].can_id, 31);
    check(protocol.decode(rx2, sf) == DecodeResult::LengthError, "decode: short current -> LengthError");
    // finger needs UINT16 x 17 = 34 B, 33 B is short
    auto rx3 = make_frame(f[4].can_id, 33);
    check(protocol.decode(rx3, sf) == DecodeResult::LengthError, "decode: short finger -> LengthError");
    // palm2 needs UINT16 x 18 = 36 B, 35 B is short
    auto rx4 = make_frame(f[11].can_id, 35);
    check(protocol.decode(rx4, sf) == DecodeResult::LengthError, "decode: short palm2 -> LengthError");
  }

  // ConflictingCommand: this hand's command ID, host to hand only, means another master commands
  {
    // The command IDs are rx_filters[12..16], each checked
    for (std::size_t i = 12; i < 17; ++i) {
      auto rx = make_frame(f[i].can_id, 64);
      check(protocol.decode(rx, sf) == DecodeResult::ConflictingCommand,
            "decode: command id -> ConflictingCommand");
    }
  }

  // Decoded: velocity INT32, LE int32 read at the exact length 64
  {
    auto rx = make_frame(f[1].can_id, 64);
    put_le32(rx.data + 0 * 4, -12345);
    put_le32(rx.data + 3 * 4, 0x0055AA33);
    StateFrames v{};
    check(protocol.decode(rx, v) == DecodeResult::Decoded, "decode velocity: result Decoded");
    check(v.actual_velocity[0] == -12345, "decode velocity: LE int32 slot0 (signed)");
    check(v.actual_velocity[3] == 0x0055AA33, "decode velocity: LE int32 slot3");
  }

  // Decoded: current INT16, LE int16 with sign at 32 B
  {
    auto rx = make_frame(f[2].can_id, 32);
    put_le16(rx.data + 0 * 2, static_cast<std::uint16_t>(static_cast<std::int16_t>(-2)));  // 0xFFFE
    put_le16(rx.data + 5 * 2, 0x1234);
    StateFrames c{};
    check(protocol.decode(rx, c) == DecodeResult::Decoded, "decode current: result Decoded");
    check(c.actual_current[0] == -2, "decode current: LE int16 slot0 (signed)");
    check(c.actual_current[5] == 0x1234, "decode current: LE int16 slot5");
  }

  // Decoded: tactile finger (thumb is finger0), UINT16 x 17
  {
    auto rx = make_frame(f[4].can_id, static_cast<std::uint8_t>(kTactileTaxelsPerFinger * 2));
    put_le16(rx.data + 0 * 2, 0xABCD);
    put_le16(rx.data + (kTactileTaxelsPerFinger - 1) * 2, 0x0102);
    StateFrames t{};
    check(protocol.decode(rx, t) == DecodeResult::Decoded, "decode tactile thumb: result Decoded");
    check(t.tactile_thumb[0] == 0xABCD, "decode tactile thumb: taxel0");
    check(t.tactile_thumb[kTactileTaxelsPerFinger - 1] == 0x0102, "decode tactile thumb: last taxel");
  }

  // Decoded: palm upper, lower and palm2, each at its minimum length
  {
    auto up = make_frame(f[9].can_id, static_cast<std::uint8_t>(kPalm1UpperCount * 2));
    put_le16(up.data + 0, 0x1111);
    StateFrames s{};
    check(protocol.decode(up, s) == DecodeResult::Decoded, "decode palm upper: Decoded");
    check(s.palm1_upper[0] == 0x1111, "decode palm upper: cell0");

    auto lo = make_frame(f[10].can_id, static_cast<std::uint8_t>(kPalm1LowerCount * 2));
    put_le16(lo.data + 0, 0x2222);
    check(protocol.decode(lo, s) == DecodeResult::Decoded, "decode palm lower: Decoded");
    check(s.palm1_lower[0] == 0x2222, "decode palm lower: cell0");

    auto p2 = make_frame(f[11].can_id, static_cast<std::uint8_t>(kPalm2Count * 2));
    put_le16(p2.data + 0, 0x3333);
    check(protocol.decode(p2, s) == DecodeResult::Decoded, "decode palm2: Decoded");
    check(s.palm2[0] == 0x3333, "decode palm2: cell0");
  }

  // Decoded: a frame longer than the minimum (CAN FD DLC padding) passes, only shorter is refused
  {
    auto rx = make_frame(f[2].can_id, 64);  // current needs 32 B, 64 B of padding is fine
    StateFrames c{};
    check(protocol.decode(rx, c) == DecodeResult::Decoded, "decode: padded (len>min) current -> Decoded");
  }
}

// 2) frames_to_hand_state(): tactile mapping and palm flattening
void test_frames_to_hand_state()
{
  Protocol protocol(HandSide::Left);
  StateFrames sf{};

  // Taxel i of each finger holds finger_base + i, which shows a mixed finger mapping
  const std::uint16_t finger_base[kFingerCount] = {1000, 2000, 3000, 4000, 5000};
  for (std::size_t i = 0; i < kTactileTaxelsPerFinger; ++i) {
    sf.tactile_thumb[i]  = static_cast<std::uint16_t>(finger_base[0] + i);
    sf.tactile_index[i]  = static_cast<std::uint16_t>(finger_base[1] + i);
    sf.tactile_middle[i] = static_cast<std::uint16_t>(finger_base[2] + i);
    sf.tactile_ring[i]   = static_cast<std::uint16_t>(finger_base[3] + i);
    sf.tactile_baby[i]   = static_cast<std::uint16_t>(finger_base[4] + i);
  }

  // The three palm pads carry the pad and local index in the value: upper 10000+, lower 20000+,
  // palm2 30000+
  for (std::size_t i = 0; i < kPalm1UpperCount; ++i)
    sf.palm1_upper[i] = static_cast<std::uint16_t>(10000 + i);
  for (std::size_t i = 0; i < kPalm1LowerCount; ++i)
    sf.palm1_lower[i] = static_cast<std::uint16_t>(20000 + i);
  for (std::size_t i = 0; i < kPalm2Count; ++i)
    sf.palm2[i] = static_cast<std::uint16_t>(30000 + i);

  // A few actuator readings for the cast path
  sf.actual_position[7] = -777;
  sf.actual_velocity[2] = 321;
  sf.actual_current[9]  = -50;

  HandSnapshot state{};
  protocol.frames_to_hand_state(sf, state);
  const auto& taxels = state.tactile.values;

  // Five finger tactile mapping: finger f taxel i at f * 17 + i, == finger_base[f] + i
  bool finger_ok = true;
  for (std::size_t fdx = 0; fdx < kFingerCount; ++fdx)
    for (std::size_t i = 0; i < kTactileTaxelsPerFinger; ++i)
      finger_ok &= (taxels[fdx * kTactileTaxelsPerFinger + i] == static_cast<double>(finger_base[fdx] + i));
  check(finger_ok, "frames_to_hand_state: tactile 5-finger mapping (thumb,index,middle,ring,baby)");

  // The palm flattening index arithmetic against an independent oracle, after the 85 finger taxels:
  //   [85 .. 104]   <- palm1_upper[i]          (== 10000+i)
  //   [105 .. 124]  <- palm1_lower[i]          (== 20000+i)
  //   [125 .. 142]  <- palm2[i]                (== 30000+i)
  const std::size_t palm = kFingerCount * kTactileTaxelsPerFinger;
  bool palm_ok = (kPalmTactileCount == kPalm1UpperCount + kPalm1LowerCount + kPalm2Count);
  check(palm_ok, "frames_to_hand_state: palm total = 20+20+18 = 58");
  bool upper_ok = true, lower_ok = true, palm2_ok = true;
  for (std::size_t i = 0; i < kPalm1UpperCount; ++i)
    upper_ok &= (taxels[palm + i] == static_cast<double>(10000 + i));
  for (std::size_t i = 0; i < kPalm1LowerCount; ++i)
    lower_ok &= (taxels[palm + kPalm1UpperCount + i] == static_cast<double>(20000 + i));
  for (std::size_t i = 0; i < kPalm2Count; ++i)
    palm2_ok &= (taxels[palm + kPalm1UpperCount + kPalm1LowerCount + i] == static_cast<double>(30000 + i));
  check(upper_ok, "frames_to_hand_state: palm[0..19] <- palm1_upper");
  check(lower_ok, "frames_to_hand_state: palm[20..39] <- palm1_lower");
  check(palm2_ok, "frames_to_hand_state: palm[40..57] <- palm2");

  // A raw value above 32767 is not sign extended into int32 (0xFFFF -> 65535, not -1)
  {
    StateFrames high = sf;
    high.tactile_baby[kTactileTaxelsPerFinger - 1] = 0xFFFF;
    high.palm2[kPalm2Count - 1] = 0xFFFF;
    HandSnapshot s{};
    protocol.frames_to_hand_state(high, s);
    check(s.tactile.values[palm - 1] == 65535,
          "frames_to_hand_state: finger 0xFFFF -> 65535");
    check(s.tactile.values[kTaxelCapacity - 1] == 65535,
          "frames_to_hand_state: palm 0xFFFF -> 65535");
  }

  // Actuator reading casts
  check(state.actuators.position_count[7] == -777.0, "frames_to_hand_state: position_count cast");
  check(state.actuators.velocity_rpm[2] == 321.0, "frames_to_hand_state: velocity_rpm cast");
  check(state.actuators.current_mA[9] == -50.0, "frames_to_hand_state: current_mA cast");
}

// 3) frames_to_actuator_status(): enabled mask and error code mapping
void test_frames_to_actuator_status()
{
  Protocol protocol(HandSide::Left);
  StateFrames sf{};

  // Enabled is (status & 0x6F) == 0x27, bits outside the mask (4 = 0x10, 7 = 0x80) do not matter
  sf.status_word[0] = 0x0027;                 // exact Operation Enabled -> true
  sf.status_word[1] = 0x0027 | 0x10 | 0x80;   // bits outside the mask set -> still true
  sf.status_word[2] = 0x0000;                 // -> false
  sf.status_word[3] = 0x002F;                 // bit3 (0x08) set -> false
  sf.status_word[4] = 0x0067;                 // bit6 (0x40) set -> false
  sf.status_word[5] = 0x0023;                 // bit2 (0x04) missing -> false

  // error_code (uint16) to the ActuatorErrorCode enum
  sf.error_code[0] = 0x0000;  // None
  sf.error_code[1] = 0x2310;  // OverCurrentError
  sf.error_code[2] = 0x8611;  // FollowingError
  sf.error_code[3] = 0xFF24;  // SerialEncoderChannelAError
  sf.error_code[4] = 0x1234;  // a value with no name -> cast as is, not dropped

  ActuatorStatus status{};
  protocol.frames_to_actuator_status(sf, status);

  // Enabled against an independent oracle that reimplements the mask
  auto oracle_enabled = [](std::uint16_t sw) { return (sw & 0x6F) == 0x27; };
  bool enabled_ok = true;
  for (std::size_t i = 0; i < 6; ++i)
    enabled_ok &= (status.enabled[i] == oracle_enabled(sf.status_word[i]));
  check(enabled_ok, "frames_to_actuator_status: enabled mask (0x6F)==0x27 incl. don't-care bits");
  // Each expected value spelled out too
  check(status.enabled[0] == true,  "status.enabled[0]: 0x0027 -> enabled");
  check(status.enabled[1] == true,  "status.enabled[1]: 0x00B7 (bits outside the mask) -> enabled");
  check(status.enabled[2] == false, "status.enabled[2]: 0x0000 -> disabled");
  check(status.enabled[3] == false, "status.enabled[3]: 0x002F (bit3) -> disabled");
  check(status.enabled[4] == false, "status.enabled[4]: 0x0067 (bit6) -> disabled");
  check(status.enabled[5] == false, "status.enabled[5]: 0x0023 (bit2 missing) -> disabled");

  // error_code to ActuatorErrorCode
  check(status.error_code[0] == ActuatorErrorCode::None, "status.error_code[0]: 0x0000 -> None");
  check(status.error_code[1] == ActuatorErrorCode::OverCurrentError,
        "status.error_code[1]: 0x2310 -> OverCurrentError");
  check(status.error_code[2] == ActuatorErrorCode::FollowingError,
        "status.error_code[2]: 0x8611 -> FollowingError");
  check(status.error_code[3] == ActuatorErrorCode::SerialEncoderChannelAError,
        "status.error_code[3]: 0xFF24 -> SerialEncoderChannelAError");
  check(status.error_code[4] == static_cast<ActuatorErrorCode>(0x1234),
        "status.error_code[4]: unnamed 0x1234 -> raw cast (no drop)");

  // silent: the status words above already set slots 0 to 5
  sf.actual_position[7] = 1;
  ActuatorStatus silent_status{};
  protocol.frames_to_actuator_status(sf, silent_status);
  check(!silent_status.silent[0], "status.silent[0]: a status word -> not silent");
  check(!silent_status.silent[2], "status.silent[2]: status word 0 with an error code -> not silent");
  check(!silent_status.silent[7], "status.silent[7]: a position alone -> not silent");
  check(silent_status.silent[8], "status.silent[8]: every value 0 -> silent");
}

// 4) HandSide::Right: the CAN IDs chosen per side
void test_right_side_ids()
{
  Protocol left(HandSide::Left);
  Protocol right(HandSide::Right);

  const auto lf = left.rx_filters();
  const auto rf = right.rx_filters();
  // Left 0x2xx and right 0x1xx, checked on the first filter (state_position)
  check(lf[0].can_id == 0x221, "left rx_filters[0] = 0x221 (state_position)");
  check(rf[0].can_id == 0x121, "right rx_filters[0] = 0x121 (state_position)");

  StateFrames sf{};

  // A left state ID on the right protocol is not in its set, Unknown
  {
    auto rx = make_frame(0x221, 64);
    check(right.decode(rx, sf) == DecodeResult::Unknown, "right protocol: left id 0x221 -> Unknown");
  }
  // A right ID on the left protocol is Unknown too
  {
    auto rx = make_frame(0x121, 64);
    check(left.decode(rx, sf) == DecodeResult::Unknown, "left protocol: right id 0x121 -> Unknown");
  }
  // The right protocol decodes the right position ID
  {
    auto rx = make_frame(0x121, 64);
    put_le32(rx.data + 0, 0x0A0B0C0D);
    StateFrames v{};
    check(right.decode(rx, v) == DecodeResult::Decoded, "right protocol: right id 0x121 -> Decoded");
    check(v.actual_position[0] == 0x0A0B0C0D, "right protocol: decoded LE int32");
  }
  // The right command ID (0x111) is ConflictingCommand
  {
    auto rx = make_frame(0x111, 64);
    check(right.decode(rx, sf) == DecodeResult::ConflictingCommand,
          "right protocol: right cmd id 0x111 -> ConflictingCommand");
  }
}

// 5) decode() names the state frame, bit i of a frame mask being StateFrame i
void test_decode_names_the_frame()
{
  Protocol protocol(HandSide::Left);
  constexpr std::uint32_t kLeftStateIds[kStateFrameCount] = {
      0x221, 0x222, 0x223, 0x224, 0x231, 0x232, 0x233, 0x234, 0x235, 0x236, 0x237, 0x238};
  bool named = true;
  for (std::size_t i = 0; i < kStateFrameCount; ++i) {
    StateFrames sf{};
    StateFrame frame{};
    auto rx = make_frame(kLeftStateIds[i], 64);
    named &= protocol.decode(rx, sf, frame) == DecodeResult::Decoded && frame == static_cast<StateFrame>(i);
  }
  check(named, "decode(): each of the 12 left state ids names its StateFrame in mask order");
  check((kHandFrameMask | kTactileFrameMask) == 0x0FFF && (kHandFrameMask & kTactileFrameMask) == 0,
        "the hand and tactile masks split the 12 frames");
}

}  // namespace

int main()
{
  test_decode_classification();
  test_frames_to_hand_state();
  test_frames_to_actuator_status();
  test_right_side_ids();
  test_decode_names_the_frame();

  if (g_failures == 0) {
    std::printf("protocol_test: PASS\n");
    return 0;
  }
  std::printf("protocol_test: %d failure(s)\n", g_failures);
  return g_failures;
}
