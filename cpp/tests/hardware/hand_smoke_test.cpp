// Hardware smoke: connect, read the state and disconnect with no torque
// HAND_TEST_CAN=can0 ctest -L hardware, HAND_TEST_SIDE and HAND_TEST_MODEL optional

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
    hand.connect();  // blocking, 10 s timeout, no torque
    ah2::HandState state;
    ah2::Diagnostics diagnostics;
    for (int i = 0; i < 5; ++i) {
      hand.get_state(state);
      hand.get_diagnostics(diagnostics);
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
