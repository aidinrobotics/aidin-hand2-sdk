// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

// AIDIN Hand Gen2 SDK, tactile readings and the tactile bias
//
// Prints raw tactile values, takes the bias with set_tactile_bias(), then prints the largest
// difference from the bias per tactile area until Ctrl-C. reset_tactile_bias() at the end brings
// the raw values back. Stays in Connected, so nothing moves.
//
// Run as: 15_tactile [left|right] [interface=can0] [hand_model=gen2|gen2b]
// Needs a real hand. Keep your hands off it until the bias is taken.

#include <atomic>
#include <chrono>
#include <cstdarg>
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
// A signal only asks the display loop to stop, so the HandManager destructor still runs.
std::atomic<bool> g_shutdown{false};

constexpr const char* kName = "[example15]";

// Writes "[time] [name] [level] " in the layout of the SDK console log
void print_prefix(const char* level);
// One line in the layout of the SDK console log
void print_line(const char* level, const char* format, ...);
// The same line rewritten in place, for values that change while a pose is held
void print_live(const char* format, ...);
}  // namespace

int main(int argc, char** argv)
{
  for (const int signal_number : {SIGINT, SIGTERM, SIGHUP, SIGTSTP}) {
    std::signal(signal_number, [](int) { g_shutdown.store(true); });
  }

  const HandSide side = (argc > 1 && std::string(argv[1]) == "right") ? HandSide::Right : HandSide::Left;
  const std::optional<HandModel> hand_model = parse_hand_model(argc > 3 ? argv[3] : "gen2");
  if (!hand_model) {
    print_line("error", "hand_model must be gen2 or gen2b, got %s", argv[3]);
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
    const HandDescription& description = hand.get_description();
    HandState state(description);
    hand.get_state(state);
    print_line("info", "raw values, taxels 0-5");
    std::printf("index");
    for (std::size_t t = 0; t < 6; ++t) {
      std::printf(" %7d", state.tactile[TactileArea::Index][t]);
    }
    std::printf("\npalm ");
    for (std::size_t t = 0; t < 6; ++t) {
      std::printf(" %7d", state.tactile[TactileArea::Palm][t]);
    }
    std::printf("\n");
    print_line("info", "raw values do not show contact");

    // 2) Take the bias with nothing in contact. It applies from the next cycle, so wait one
    print_line("info", "taking the bias, keep your hands off the hand");
    hand.set_tactile_bias();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    const TactileState bias = hand.get_tactile_bias();
    print_line("info", "bias, taxels 0-5");
    std::printf("index");
    for (std::size_t t = 0; t < 6; ++t) {
      std::printf(" %7d", bias[TactileArea::Index][t]);
    }
    std::printf("\n");

    print_line("info", "touch a fingertip or the palm, ctrl-c to finish");
    print_line("info", "per area: largest difference from the bias, then its taxel");

    while (!g_shutdown.load()) {
      hand.get_state(state);

      // 3) Per area this hand has, the taxel with the largest difference
      std::string line;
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
        char entry[48];
        std::snprintf(entry, sizeof(entry), "%s %6d t%-2zu  ", to_string(area), peak, peak_taxel);
        line += entry;
      }
      print_live("%s", line.c_str());

      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    std::printf("\n");

    // 4) Back to raw values, the bias otherwise stays until reset
    hand.reset_tactile_bias();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    hand.get_state(state);
    print_line("info", "raw values again, taxels 0-5");
    std::printf("index");
    for (std::size_t t = 0; t < 6; ++t) {
      std::printf(" %7d", state.tactile[TactileArea::Index][t]);
    }
    std::printf("\n");
    print_line("info", "done");
  } catch (const Exception& error) {
    print_line("error", "%s", error.what());
    return 1;
  }

  return 0;
}

namespace
{
void print_prefix(const char* level)
{
  const long long ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                           std::chrono::system_clock::now().time_since_epoch())
                           .count();
  char level_field[16];
  std::snprintf(level_field, sizeof(level_field), "[%s]", level);
  std::printf("[%lld.%09lld] %-13s %-10s ", ns / 1000000000, ns % 1000000000, kName, level_field);
}

void print_line(const char* level, const char* format, ...)
{
  print_prefix(level);
  va_list args;
  va_start(args, format);
  std::vprintf(format, args);
  va_end(args);
  std::printf("\n");
  std::fflush(stdout);
}

void print_live(const char* format, ...)
{
  std::printf("\r\033[K");
  print_prefix("info");
  va_list args;
  va_start(args, format);
  std::vprintf(format, args);
  va_end(args);
  std::fflush(stdout);
}
}  // namespace
