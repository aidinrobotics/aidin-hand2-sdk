// Hardware smoke, run only with a real hand attached (ctest label "hardware")
//
// Gate: without HAND_TEST_CAN it skips and passes, safe on CI and development machines
// On a real hand:
//   HAND_TEST_CAN=can0 [HAND_TEST_SIDE=left|right] [HAND_TEST_MODEL=gen2|gen2b] ctest -L hardware
//
// Listen-only: connect (observation only, no torque), read the state, disconnect, destroy
// No run(), home() or set_command(), which move the hand
//
// Checks the RX on a real hand and a clean shutdown: a watchdog fails the test when connect,
// disconnect or destroy does not return in time

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>

#include <aidin_hand2/aidin_hand2.hpp>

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

constexpr int kWatchdogSeconds = 15;

void listen_only_smoke(const char* iface, aidin_hand2::HandSide side)
{
  namespace ah2 = aidin_hand2;
  ah2::HandManager manager;
  const char* model_env = std::getenv("HAND_TEST_MODEL");
  const ah2::HandModel model =
      ah2::parse_hand_model(model_env != nullptr ? model_env : "gen2").value_or(ah2::HandModel::Gen2);
  ah2::HandConfig config{iface, side, model};
  config.auto_home = false;  // observation only

  ah2::Hand hand = manager.create(config);
  try {
    hand.connect();  // blocks until the first frame, about 300 ms, no torque
    // Read the state a few times and expect no exception
    for (int i = 0; i < 5; ++i) {
      (void)hand.get_state();
      (void)hand.get_diagnostics();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    hand.disconnect();  // not running, closes straight to Disconnected
  } catch (const ah2::Exception& e) {
    check(false, "hardware smoke: exception during connect, observe or disconnect");
    std::printf("  (E%u: %s)\n", unsigned{e.code()}, e.what());
  }
  manager.destroy(hand);
}

}  // namespace

int main()
{
  const char* iface = std::getenv("HAND_TEST_CAN");
  if (iface == nullptr || iface[0] == '\0') {
    std::printf("hand_smoke_test: SKIPPED, set HAND_TEST_CAN=can0 (and optionally "
                "HAND_TEST_SIDE=left|right) to run against real hardware.\n");
    return 0;  // no hardware, counted as a pass
  }
  const char* side_env = std::getenv("HAND_TEST_SIDE");
  const aidin_hand2::HandSide side =
      (side_env != nullptr && std::string(side_env) == "right") ? aidin_hand2::HandSide::Right
                                                                : aidin_hand2::HandSide::Left;

  // A smoke that does not finish in time is a hang, which fails the process
  std::atomic<bool> done{false};
  std::thread watchdog([&done] {
    for (int i = 0; i < kWatchdogSeconds * 10 && !done.load(std::memory_order_acquire); ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    if (!done.load(std::memory_order_acquire)) {
      std::fprintf(stderr, "FAIL: hardware smoke timed out after %ds, connect/disconnect/destroy "
                           "did not return (hang?).\n", kWatchdogSeconds);
      std::fflush(stderr);
      std::_Exit(1);
    }
  });
  watchdog.detach();

  std::printf("hand_smoke_test: running against %s (%s)\n", iface,
              side == aidin_hand2::HandSide::Right ? "right" : "left");
  listen_only_smoke(iface, side);
  done.store(true, std::memory_order_release);

  if (g_failures == 0) {
    std::printf("hand_smoke_test: PASS\n");
  }
  return g_failures;
}
