// Protocol payload byte order and the two sections of status word and effort frames
// Holds on a little endian host only

#include <linux/can.h>

#include <cstdint>
#include <cstdio>
#include <cstring>

#include "hand_core/comms/canfd/protocol.hpp"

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

// Shift based LE oracle, independent of the library memcpy
void put_le16(std::uint8_t* b, std::uint16_t v) { b[0] = std::uint8_t(v); b[1] = std::uint8_t(v >> 8); }
void put_le32(std::uint8_t* b, std::int32_t s)
{
  const std::uint32_t v = static_cast<std::uint32_t>(s);
  b[0] = std::uint8_t(v); b[1] = std::uint8_t(v >> 8); b[2] = std::uint8_t(v >> 16); b[3] = std::uint8_t(v >> 24);
}
std::uint16_t get_le16(const std::uint8_t* b) { return std::uint16_t(b[0] | (std::uint16_t(b[1]) << 8)); }
std::int32_t get_le32(const std::uint8_t* b)
{
  return std::int32_t(std::uint32_t(b[0]) | (std::uint32_t(b[1]) << 8) |
                      (std::uint32_t(b[2]) << 16) | (std::uint32_t(b[3]) << 24));
}

}  // namespace

int main()
{
  using namespace aidin_hand2;
  using namespace aidin_hand2::canfd;

  Protocol protocol(HandSide::Left);
  const auto filters = protocol.rx_filters();  // [0] position, [3] status_word

  // 1) decode: the position frame reads LE int32
  {
    canfd_frame rx{};
    rx.can_id = filters[0].can_id;
    rx.len = 64;
    put_le32(rx.data, 0x01020304);
    StateFrames sf{};
    check(protocol.decode(rx, sf) == DecodeResult::Decoded, "decode position: result");
    // position is taken as is, in the drive's origin
    check(sf.actual_position[0] == 0x01020304, "decode position: LE int32");
  }

  // 2) decode: the status word frame, status in bytes 0-31 and error in 32-63
  {
    canfd_frame rx{};
    rx.can_id = filters[3].can_id;
    rx.len = 64;
    put_le16(rx.data + 0,  0x0027);
    put_le16(rx.data + 32, 0x2310);
    StateFrames sf{};
    protocol.decode(rx, sf);
    check(sf.status_word[0] == 0x0027, "decode statusword: status section");
    check(sf.error_code[0]  == 0x2310, "decode statusword: error section");
  }

  // 3) encode: target_position LE int32, effort target in bytes 0-31 and max in 32-63
  {
    CommandFrames cf{};
    cf.target_position[0] = 0x0A0B0C0D;
    cf.target_effort[0]   = 0x1122;
    cf.max_effort[0]  = 0x3344;
    TxFrames tx{};
    protocol.init_tx(tx);
    protocol.encode(cf, tx);
    check(get_le32(tx.target_position.data) == 0x0A0B0C0D, "encode position: LE int32");
    check(get_le16(tx.target_effort.data + 0)  == 0x1122, "encode effort: target section");
    check(get_le16(tx.target_effort.data + 32) == 0x3344, "encode effort: max section");
  }

  // 4) encode scatter: SDK actuator i goes to wire slot i
  {
    CommandFrames cf{};
    for (std::size_t i = 0; i < kActuatorCount; ++i)
      cf.target_position[i] = static_cast<std::int32_t>(1000 + i);
    TxFrames tx{};
    protocol.init_tx(tx);
    protocol.encode(cf, tx);
    bool ok = true;
    for (std::size_t i = 0; i < kActuatorCount; ++i)
      ok &= (get_le32(tx.target_position.data + i * 4) == static_cast<std::int32_t>(1000 + i));
    check(ok, "encode scatter: SDK i -> wire slot i");
  }

  // 5) round trip: decoding the encoded wire bytes keeps the SDK order
  {
    CommandFrames cf{};
    for (std::size_t i = 0; i < kActuatorCount; ++i)
      cf.target_position[i] = static_cast<std::int32_t>(3000 + i);
    TxFrames tx{};
    protocol.init_tx(tx);
    protocol.encode(cf, tx);
    canfd_frame rx{};
    rx.can_id = filters[0].can_id;  // state position
    rx.len = 64;
    std::memcpy(rx.data, tx.target_position.data, 64);
    StateFrames sf{};
    protocol.decode(rx, sf);
    bool ok = true;
    for (std::size_t i = 0; i < kActuatorCount; ++i)
      ok &= (sf.actual_position[i] == cf.target_position[i]);
    check(ok, "round-trip encode->decode preserves SDK order (left)");
  }

  if (g_failures == 0) {
    std::printf("byte_order_test: OK\n");
    return 0;
  }
  std::printf("byte_order_test: %d failure(s)\n", g_failures);
  return 1;
}
