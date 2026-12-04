// The realtime path keeps its own fixed-size types, so RealtimeBuffer can hold them
// The tactile snapshot is one flat array: five fingers of 17, then the palm of 58

#include <cstdio>
#include <type_traits>

#include "hand_core/comms/canfd/protocol.hpp"
#include "types/hand_command.hpp"
#include "types/hand_snapshot.hpp"
#include "types/public_conversion.hpp"

namespace
{

using namespace aidin_hand2;

int g_failures = 0;

void check(bool ok, const char* what)
{
  if (!ok) {
    std::printf("FAIL: %s\n", what);
    ++g_failures;
  }
}

static_assert(std::is_trivially_copyable_v<HandSnapshot>);
static_assert(std::is_trivially_copyable_v<DiagnosticsSnapshot>);
static_assert(std::is_trivially_copyable_v<TactileSnapshot>);
static_assert(std::is_trivially_copyable_v<HandCommand>);
static_assert(std::is_trivially_copyable_v<ControllerConfig>);

void test_tactile_order()
{
  const canfd::Protocol protocol(HandSide::Right);
  canfd::StateFrames frames{};
  frames.tactile_index[7] = 7007;
  frames.palm2[0] = 9000;

  HandSnapshot snapshot{};
  protocol.frames_to_hand_state(frames, snapshot);

  check(snapshot.tactile.values[24] == 7007, "index taxel 7 is at 17 + 7");
  check(snapshot.tactile.values[125] == 9000, "palm2 taxel 0 is at 85 + 40");
}

void test_public_tactile()
{
  HandSnapshot snapshot{};
  snapshot.tactile.values[24] = 7007;
  snapshot.tactile.values[125] = 9000;

  HandState state;
  to_public(snapshot, get_description(HandModel::Gen2), state);

  check(state.tactile[TactileArea::Index][7] == 7007, "public index taxel 7");
  check(state.tactile[TactileArea::Palm][40] == 9000, "public palm taxel 40");
}

}  // namespace

int main()
{
  test_tactile_order();
  test_public_tactile();
  if (g_failures == 0) {
    std::printf("hand_snapshot_test: PASS\n");
  }
  return g_failures;
}
