// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

// AIDIN Hand Gen2 SDK, tactile readings and the tactile bias
//
// Prints raw tactile values, takes the bias with set_tactile_bias(), then prints the largest
// difference from the bias per tactile area until Ctrl-C. reset_tactile_bias() at the end brings
// the raw values back. Stays in Connected, so nothing moves.
//
// Run as: 15_tactile [right|left] [interface=can0] [hand_model=gen2|gen2b]
// Needs a real hand. Keep your hands off it until the bias is taken.

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <csignal>
#include <string>
#include <thread>

#include <aidin_hand2/aidin_hand2.hpp>

using namespace aidin_hand2;

namespace
{
// A signal only asks the display loop to stop. The HandManager destructor is what closes the
// link, so the point is to leave the loop and reach that destructor.
std::atomic<bool> g_shutdown{false};
}  // namespace

int main(int argc, char** argv)
{
  for (const int signal_number : {SIGINT, SIGTERM, SIGHUP, SIGTSTP}) {
    std::signal(signal_number, [](int) { g_shutdown.store(true); });
  }

  const HandSide side = (argc > 1 && std::string(argv[1]) == "left") ? HandSide::Left : HandSide::Right;
  const std::optional<HandModel> hand_model = parse_hand_model(argc > 3 ? argv[3] : "gen2");
  if (!hand_model) {
    std::fprintf(stderr, "[example] hand_model must be gen2 or gen2b, got %s\n", argv[3]);
    return 1;
  }

  try {
    HandConfig config{argc > 2 ? argv[2] : "can0", side, *hand_model};
    config.auto_home = false;  // this example stays in Connected, so homing never comes up

    HandManager manager;
    Hand hand = manager.create(config);
    hand.connect();
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    // 1) Raw values before the bias, read from a HandState kept in a variable
    const HandState first = hand.get_state();
    std::printf("[example] raw values, index finger taxels 0-5:");
    for (std::size_t t = 0; t < 6; ++t) {
      std::printf(" %7d", first.tactile[TactileArea::Index][t]);
    }
    std::printf("\n");
    std::printf("[example] raw values, palm taxels 0-5:        ");
    for (std::size_t t = 0; t < 6; ++t) {
      std::printf(" %7d", first.tactile[TactileArea::Palm][t]);
    }
    std::printf("\n\n[example] none of those say whether anything is touching the hand\n\n");

    // 2) Take the bias with nothing in contact. It applies from the next cycle, so wait one
    std::printf("[example] taking the bias — keep your hands off the hand\n");
    hand.set_tactile_bias();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    const TactileState bias = hand.get_tactile_bias();
    std::printf("[example] bias taken, index finger taxels 0-5:   ");
    for (std::size_t t = 0; t < 6; ++t) {
      std::printf(" %7d", bias[TactileArea::Index][t]);
    }
    std::printf("\n\n");

    // 3) Contact threshold chosen for this example, the SDK does not provide one
    constexpr int kContactThreshold = 200;

    std::printf("[example] touch a fingertip or the palm, Ctrl-C to finish\n");
    std::printf("[example] each column is one area: peak deviation, then which taxel, then contact\n\n");

    const HandDescription& description = hand.get_description();
    HandState state(description);

    while (!g_shutdown.load()) {
      hand.get_state(state);

      // 4) Per area this hand has, the taxel with the largest difference
      std::printf("\r\033[K[example] ");
      for (TactileArea area : description.tactile_areas) {
        int         peak       = 0;
        std::size_t peak_taxel = 0;
        const Taxels taxels = state.tactile[area];
        for (std::size_t t = 0; t < taxels.size(); ++t) {
          const int deviation = std::abs(taxels[t]);
          if (deviation > peak) {
            peak       = deviation;
            peak_taxel = t;
          }
        }
        std::printf("%s %6d t%-2zu %s  ", to_string(area), peak, peak_taxel,
                    peak > kContactThreshold ? "**" : "  ");
      }
      std::fflush(stdout);

      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    std::printf("\n\n");

    // 5) Back to raw values, the bias otherwise stays until reset
    hand.reset_tactile_bias();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    const HandState raw = hand.get_state();
    std::printf("[example] bias reset, raw again, index finger taxels 0-5:");
    for (std::size_t t = 0; t < 6; ++t) {
      std::printf(" %7d", raw.tactile[TactileArea::Index][t]);
    }
    std::printf("\n[example] done — call set_tactile_bias() again whenever nothing is in contact\n");
  } catch (const Exception& error) {
    std::printf("\n[example] failed: %s\n", error.what());
    return 1;
  }

  return 0;
}
