// Purpose: how the tactile bias is applied within one RT loop cycle, no hardware
//   (a) with no request the raw values pass through and the bias is 0
//   (b) the cycle that takes a set request uses its own raw values as the bias and reads 0
//   (c) later cycles read raw minus bias, negative differences down to -65535 included
//   (d) a request is consumed once, and only that cycle pushes an event for the log
//   (e) after a reset request the raw values return and the bias is 0
//   (f) in Disconnected, with no RT loop, set and reset are refused with E202

#include <cstdio>

#include <aidin_hand2/types/config.hpp>
#include <aidin_hand2/types/state.hpp>

#include "hand_core/hand_core.hpp"
#include "types/public_conversion.hpp"

using namespace aidin_hand2;

namespace aidin_hand2::test
{
struct HandCoreTestPeer {
  static void request_set(HandCore& core)
  {
    core.request_tactile_bias_.store(HandCore::TactileBiasRequest::Set);
  }
  static void request_reset(HandCore& core)
  {
    core.request_tactile_bias_.store(HandCore::TactileBiasRequest::Reset);
  }
  static void apply(HandCore& core, HandSnapshot& state, std::uint64_t cycle)
  {
    core.apply_tactile_bias(state, cycle);
  }
  // One event pushed this cycle, false when there is none
  static bool pop_event(HandCore& core, RealtimeEvent& out) { return core.event_ring_.pop(out); }
};
}  // namespace aidin_hand2::test

namespace
{
using test::HandCoreTestPeer;

int g_failures = 0;

void check(bool ok, const char* what)
{
  if (!ok) { std::printf("  FAIL: %s\n", what); ++g_failures; }
}

// Constructed only, the socket is never opened
HandConfig make_config()
{
  return HandConfig{"ah2_no_such_iface", HandSide::Right, HandModel::Gen2};
}

// Finger f taxel t and palm taxel t in the flat snapshot
std::size_t finger_taxel(std::size_t f, std::size_t t) { return f * kTactileTaxelsPerFinger + t; }
std::size_t palm_taxel(std::size_t t) { return kFingerCount * kTactileTaxelsPerFinger + t; }

// A different value per taxel shows a mixed index, with the end values 0 and 65535 included
HandSnapshot raw_state()
{
  HandSnapshot state{};
  for (std::size_t f = 0; f < kFingerCount; ++f)
    for (std::size_t t = 0; t < kTactileTaxelsPerFinger; ++t)
      state.tactile.values[finger_taxel(f, t)] = static_cast<std::int32_t>(1000 * (f + 1) + t);
  for (std::size_t t = 0; t < kPalmTactileCount; ++t)
    state.tactile.values[palm_taxel(t)] = static_cast<std::int32_t>(20000 + t);
  state.tactile.values[finger_taxel(0, 0)] = 0;
  state.tactile.values[palm_taxel(kPalmTactileCount - 1)] = 65535;
  return state;
}

// The public bias against the raw values it was taken from
bool tactile_equal(const TactileState& a, const TactileSnapshot& b)
{
  const TactileState expected = to_public(b);
  return a.fingers == expected.fingers && a.palm == expected.palm;
}

bool tactile_all(const TactileState& s, std::int32_t value)
{
  for (const auto& finger : s.fingers)
    for (std::int32_t taxel : finger)
      if (taxel != value) return false;
  for (std::int32_t taxel : s.palm)
    if (taxel != value) return false;
  return true;
}

bool tactile_all(const TactileSnapshot& s, std::int32_t value)
{
  for (std::int32_t taxel : s.values)
    if (taxel != value) return false;
  return true;
}

// (a)
void test_no_request_passes_raw()
{
  HandCore core{make_config()};
  HandSnapshot state = raw_state();
  HandCoreTestPeer::apply(core, state, 1);
  RealtimeEvent event{};
  check(!HandCoreTestPeer::pop_event(core, event), "(a) no request pushes no event");
  check(state.tactile.values == raw_state().tactile.values, "(a) no request passes the raw values through");
  check(tactile_all(core.tactile_bias(), 0), "(a) the bias is 0");
}

// (b)(c)(d)(e)
void test_set_then_reset()
{
  HandCore core{make_config()};

  // (b) the set cycle
  HandCoreTestPeer::request_set(core);
  HandSnapshot state = raw_state();
  HandCoreTestPeer::apply(core, state, 100);
  RealtimeEvent event{};
  check(HandCoreTestPeer::pop_event(core, event) && event.kind == RealtimeEventKind::TactileBiasSet &&
            event.cycle == 100,
        "(b) TactileBiasSet is pushed with the cycle that took the set");
  check(tactile_all(state.tactile, 0), "(b) the set cycle reads 0");
  check(tactile_equal(core.tactile_bias(), raw_state().tactile), "(b) the bias is that cycle's raw values");
  check(tactile_equal(core.tactile_bias(), raw_state().tactile), "(b) a second read gives the same bias");

  // (c)(d) the next cycle, the raw values change with no request
  HandSnapshot next = raw_state();
  auto& taxels = next.tactile.values;
  taxels[finger_taxel(2, 5)] += 37;
  taxels[finger_taxel(4, 16)] -= 120;
  taxels[palm_taxel(3)] -= 20003;                     // raw 0, bias 20003
  taxels[palm_taxel(kPalmTactileCount - 1)] = 0;      // raw 0, bias 65535
  HandCoreTestPeer::apply(core, next, 101);
  check(!HandCoreTestPeer::pop_event(core, event), "(d) the request is consumed once, no event next cycle");
  check(tactile_equal(core.tactile_bias(), raw_state().tactile), "(d) the bias stays the next cycle");
  check(taxels[finger_taxel(2, 5)] == 37, "(c) positive difference");
  check(taxels[finger_taxel(4, 16)] == -120, "(c) negative difference");
  check(taxels[palm_taxel(3)] == -20003, "(c) negative difference on the palm");
  check(taxels[palm_taxel(kPalmTactileCount - 1)] == -65535, "(c) the largest negative difference -65535");
  check(taxels[finger_taxel(1, 0)] == 0, "(c) an unchanged taxel reads 0");

  // (e) the reset cycle
  HandCoreTestPeer::request_reset(core);
  HandSnapshot after = raw_state();
  HandCoreTestPeer::apply(core, after, 200);
  check(HandCoreTestPeer::pop_event(core, event) && event.kind == RealtimeEventKind::TactileBiasReset &&
            event.cycle == 200,
        "(e) TactileBiasReset is pushed with the cycle that took the reset");
  check(after.tactile.values == raw_state().tactile.values, "(e) the raw values return from the reset cycle");
  check(tactile_all(core.tactile_bias(), 0), "(e) the bias is 0 after the reset");
}

// (f)
void test_refused_without_loop()
{
  HandCore core{make_config()};
  const Status set = core.set_tactile_bias();
  check(set.code == error_code::kNotConnected, "(f) set in Disconnected is E202");
  const Status reset = core.reset_tactile_bias();
  check(reset.code == error_code::kNotConnected, "(f) reset in Disconnected is E202");
}

}  // namespace

int main()
{
  std::printf("tactile_bias_test\n");
  test_no_request_passes_raw();
  test_set_then_reset();
  test_refused_without_loop();
  if (g_failures != 0) {
    std::printf("  %d failure(s)\n", g_failures);
    return 1;
  }
  std::printf("  passed\n");
  return 0;
}
