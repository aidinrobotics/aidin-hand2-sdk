// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

// AIDIN Hand Gen2 SDK, playing a recorded motion through the joint position controller
//
// Interpolates between the waypoints below at the control rate and repeats until Ctrl-C.
//
// Run as: 21_motion_sequence [left|right] [interface=can0] [hand_model=gen2|gen2b]
// Needs a real hand. home() drives every finger into its hard stop and the motion then swings
// every finger through most of its range, so clear the space around the hand.

#include <array>
#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstddef>
#include <cstdio>
#include <csignal>
#include <string>
#include <thread>
#include <vector>

#include <aidin_hand2/aidin_hand2.hpp>

using namespace aidin_hand2;

namespace
{
constexpr const char* kName = "[example21]";

// Writes "[time] [name] [level] " in the layout of the SDK console log
void print_prefix(const char* level);
// One line in the layout of the SDK console log
void print_line(const char* level, const char* format, ...);
// The same line rewritten in place, for values that change while a pose is held
void print_live(const char* format, ...);

std::atomic<bool> g_shutdown{false};

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

// The rate of the SDK control loop, and the interpolation step that follows from it
constexpr int  kControlRate = 500;  // Hz
constexpr auto kStep        = std::chrono::microseconds(1000000 / kControlRate);

struct Waypoint {
  const char* label;
  double      dwell_sec;
  std::vector<double> target_deg;
};

// label, seconds to travel from this pose to the next, then the 16 active joints in degrees,
// one line per finger:
//   thumb   j0 j1 j2 j3   (j2 is the abduction axis)
//   index   j1 j2 j3      (j1 is the abduction axis)
//   middle  j1 j2 j3
//   ring    j1 j2 j3
//   baby    j1 j2 j3
const std::array<Waypoint, 64> kMotion = {{
    {"stretch",       0.50,
     {  5.00,  10.00,   0.00,  15.00,
      -25.42,  10.77,   0.48,
       -9.20,   2.10,   1.83,
        8.31,   2.17,   1.50,
       24.08,   9.65,   1.32}},
    {"flex",          0.50,
     {  5.00,  30.00,   0.00,  51.00,
       -2.25,   3.48,   0.97,
       -3.33,   2.10,   1.83,
       -3.02,   2.17,   1.50,
       -2.70,   4.55,   1.32}},
    {"stretch",       0.50,
     {  5.00,  10.00,   0.00,  15.00,
      -25.42,  10.77,   0.48,
       -8.42,   3.87,   1.83,
        7.70,   3.55,   1.50,
       24.08,   9.65,   1.32}},
    {"flex",          0.50,
     {  5.00,  30.00,   0.00,  51.00,
       -2.25,   3.48,   0.97,
       -3.33,   2.10,   1.83,
       -3.02,   2.17,   1.50,
       -2.70,   4.55,   1.32}},
    {"stretch",       0.50,
     {  5.00,  11.00,   0.00,  15.00,
      -25.42,  10.77,   0.48,
       -8.42,   3.87,   1.83,
        7.70,   3.55,   1.50,
       24.08,   9.65,   1.32}},
    {"flex",          0.50,
     {  5.00,  30.00,   0.00,  51.00,
       -2.25,   3.48,   0.97,
       -3.33,   2.10,   1.83,
       -3.02,   2.17,   1.50,
       -2.70,   4.55,   1.32}},
    {"stretch",       0.50,
     {  5.00,  11.00,   0.00,  15.00,
      -25.42,  10.77,   0.49,
       -8.42,   3.87,   1.83,
        7.70,   3.54,   1.50,
       24.08,   9.65,   1.32}},
    {"stair_1_p1",    0.20,
     { 15.00,   5.00, -10.00,  35.00,
        0.00,  36.61,  21.31,
        0.00,  48.03,  19.87,
        0.00,  56.62,  23.40,
        0.00,  74.26,  12.01}},
    {"stair_2_p1",    0.20,
     { 35.00,   8.00, -10.00,  38.00,
        0.00,  66.76,  25.55,
        0.00,  80.11,  15.17,
        0.00,  93.16,  12.47,
        0.00,  92.80,  51.59}},
    {"stair_3_p1",    0.20,
     { 50.00,   8.00, -10.00,  42.00,
        0.00,  83.37,  17.77,
        0.00,  93.51,  19.94,
        0.00,  93.56,  62.01,
        0.00,  93.05,  73.90}},
    {"stair_3_1_p1",  0.20,
     { 65.00,   8.00, -10.00,  48.00,
        0.00,  84.00,  42.00,
        0.00,  93.51,  73.00,
        0.00,  93.56,  70.00,
        0.00,  93.05,  73.90}},
    {"stair_4_p1",    0.20,
     { 77.00,  10.00, -10.00,  60.00,
        0.00,  93.18,  64.74,
        0.00,  93.51,  65.97,
        0.00,  93.56,  73.99,
        0.00,  87.48,  29.71}},
    {"stair_5_p1",    0.20,
     { 65.00,   8.00, -10.00,  50.00,
        0.00,  93.21,  73.63,
        0.00,  93.48,  51.87,
        0.00,  77.12,  37.41,
        0.00,  60.23,  22.90}},
    {"stair_6_p1",    0.20,
     { 55.00,   8.00, -10.00,  40.00,
        0.00,  91.21,  34.67,
        0.00,  72.88,  15.62,
        0.00,  54.24,  22.45,
        0.00,  25.58,   4.70}},
    {"stair_7_p1",    0.20,
     { 45.00,  10.00, -10.00,  23.00,
        0.00,  59.33,  19.05,
        0.00,  32.12,   4.94,
        0.00,  17.98,  14.08,
        0.00,   0.76,   3.68}},
    {"stair_8_p1",    0.20,
     { 25.00,   5.00, -10.00,   4.00,
        0.00,  19.16,  11.49,
        0.00,   8.14,   6.17,
        0.00,   1.67,   0.29,
        0.00,   0.59,  -0.06}},
    {"stair_9_p1",    0.20,
     { 15.00,   3.00,   0.00,   3.00,
        0.00,   8.55,   3.69,
        0.00,   0.49,  -0.58,
        0.00,   1.67,   0.29,
        0.00,   0.59,  -0.06}},
    {"wait_p1",       0.20,
     { 10.00,   3.00,   0.00,   3.00,
        0.00,   0.00,   0.00,
        0.00,   0.00,   0.00,
        0.00,   0.00,   0.00,
        0.00,   0.00,   0.00}},
    {"stair_1_p2",    0.15,
     { 15.00,   5.00, -10.00,  35.00,
        0.00,  36.61,  21.31,
        0.00,  48.03,  19.87,
        0.00,  56.62,  23.40,
        0.00,  74.26,  12.01}},
    {"stair_2_p2",    0.15,
     { 35.00,   8.00, -10.00,  38.00,
        0.00,  66.76,  25.55,
        0.00,  80.11,  15.17,
        0.00,  93.16,  12.47,
        0.00,  92.80,  51.59}},
    {"stair_3_p2",    0.15,
     { 50.00,   8.00, -10.00,  42.00,
        0.00,  83.37,  17.77,
        0.00,  93.51,  19.94,
        0.00,  93.56,  62.01,
        0.00,  93.05,  73.90}},
    {"stair_3_1_p2",  0.15,
     { 65.00,   8.00, -10.00,  48.00,
        0.00,  84.00,  42.00,
        0.00,  93.51,  73.00,
        0.00,  93.56,  70.00,
        0.00,  93.05,  73.90}},
    {"stair_4_p2",    0.15,
     { 77.00,  10.00, -10.00,  60.00,
        0.00,  93.18,  64.74,
        0.00,  93.51,  65.97,
        0.00,  93.56,  73.99,
        0.00,  87.48,  29.71}},
    {"stair_5_p2",    0.15,
     { 65.00,   8.00, -10.00,  50.00,
        0.00,  93.21,  73.63,
        0.00,  93.48,  51.87,
        0.00,  77.12,  37.41,
        0.00,  60.23,  22.90}},
    {"stair_6_p2",    0.15,
     { 55.00,   8.00, -10.00,  40.00,
        0.00,  91.21,  34.67,
        0.00,  72.88,  15.62,
        0.00,  54.24,  22.45,
        0.00,  25.58,   4.70}},
    {"stair_7_p2",    0.15,
     { 45.00,  10.00, -10.00,  23.00,
        0.00,  59.33,  19.05,
        0.00,  32.12,   4.94,
        0.00,  17.98,  14.08,
        0.00,   0.76,   3.68}},
    {"stair_8_p2",    0.15,
     { 25.00,   5.00, -10.00,   4.00,
        0.00,  19.16,  11.49,
        0.00,   8.14,   6.17,
        0.00,   1.67,   0.29,
        0.00,   0.59,  -0.06}},
    {"stair_9_p2",    0.15,
     { 15.00,   3.00,   0.00,   3.00,
        0.00,   8.55,   3.69,
        0.00,   0.49,  -0.58,
        0.00,   1.67,   0.29,
        0.00,   0.59,  -0.06}},
    {"wait_p2",       0.15,
     { 10.00,   3.00,   0.00,   3.00,
        0.00,   0.00,   0.00,
        0.00,   0.00,   0.00,
        0.00,   0.00,   0.00,
        0.00,   0.00,   0.00}},
    {"stair_1_p3",    0.10,
     { 15.00,   5.00, -10.00,  35.00,
        0.00,  36.61,  21.31,
        0.00,  48.03,  19.87,
        0.00,  56.62,  23.40,
        0.00,  74.26,  12.01}},
    {"stair_2_p3",    0.10,
     { 35.00,   8.00, -10.00,  38.00,
        0.00,  66.76,  25.55,
        0.00,  80.11,  15.17,
        0.00,  93.16,  12.47,
        0.00,  92.80,  51.59}},
    {"stair_3_p3",    0.10,
     { 50.00,   8.00, -10.00,  42.00,
        0.00,  83.37,  17.77,
        0.00,  93.51,  19.94,
        0.00,  93.56,  62.01,
        0.00,  93.05,  73.90}},
    {"stair_3_1_p3",  0.10,
     { 65.00,   8.00, -10.00,  48.00,
        0.00,  84.00,  42.00,
        0.00,  93.51,  73.00,
        0.00,  93.56,  70.00,
        0.00,  93.05,  73.90}},
    {"stair_4_p3",    0.10,
     { 77.00,  10.00, -10.00,  60.00,
        0.00,  93.18,  64.74,
        0.00,  93.51,  65.97,
        0.00,  93.56,  73.99,
        0.00,  87.48,  29.71}},
    {"stair_5_p3",    0.10,
     { 65.00,   8.00, -10.00,  50.00,
        0.00,  93.21,  73.63,
        0.00,  93.48,  51.87,
        0.00,  77.12,  37.41,
        0.00,  60.23,  22.90}},
    {"stair_6_p3",    0.10,
     { 55.00,   8.00, -10.00,  40.00,
        0.00,  91.21,  34.67,
        0.00,  72.88,  15.62,
        0.00,  54.24,  22.45,
        0.00,  25.58,   4.70}},
    {"stair_7_p3",    0.10,
     { 45.00,  10.00, -10.00,  23.00,
        0.00,  59.33,  19.05,
        0.00,  32.12,   4.94,
        0.00,  17.98,  14.08,
        0.00,   0.76,   3.68}},
    {"stair_8_p3",    0.10,
     { 25.00,   5.00, -10.00,   4.00,
        0.00,  19.16,  11.49,
        0.00,   8.14,   6.17,
        0.00,   1.67,   0.29,
        0.00,   0.59,  -0.06}},
    {"stair_9_p3",    0.10,
     { 15.00,   3.00,   0.00,   3.00,
        0.00,   8.55,   3.69,
        0.00,   0.49,  -0.58,
        0.00,   1.67,   0.29,
        0.00,   0.59,  -0.06}},
    {"wait_p3",       0.10,
     { 10.00,   3.00,   0.00,   3.00,
        0.00,   0.00,   0.00,
        0.00,   0.00,   0.00,
        0.00,   0.00,   0.00,
        0.00,   0.00,   0.00}},
    {"stair_1_p4",    0.05,
     { 15.00,   6.00, -10.00,  35.00,
        0.00,  41.61,  21.31,
        0.00,  53.03,  19.87,
        0.00,  61.62,  23.40,
        0.00,  79.26,  12.01}},
    {"stair_2_p4",    0.05,
     { 15.05,   6.20, -10.60,  35.00,
        0.36,  55.71,  19.82,
       -1.30,  68.03,  16.51,
        2.14,  79.08,  16.24,
        2.69,  92.96,  15.91}},
    {"stair_3_p4",    0.05,
     { 15.05,   6.20, -10.61,  35.00,
       -6.55,  84.66,  13.78,
       -3.00,  94.04,  15.17,
        0.20,  79.85,  18.88,
        0.61,  64.87,  17.20}},
    {"stair_3_1_p4",  0.05,
     { 15.05,   6.20, -10.61,  35.00,
       -5.36,  95.46,  15.91,
       -2.43,  79.29,  22.28,
        0.83,  66.85,  21.58,
        0.21,  50.94,   7.93}},
    {"stair_4_p4",    0.05,
     { 15.06,   6.20, -10.61,  35.00,
       -6.36,  78.45,  25.88,
        0.36,  65.00,  23.39,
       -0.72,  46.18,  18.06,
       -5.65,  60.28,  23.27}},
    {"stair_5_p4",    0.05,
     { 15.06,   6.20, -10.61,  35.00,
       -4.96,  65.70,  22.49,
        0.51,  44.52,  21.54,
       -3.40,  59.63,  30.36,
       -0.82,  76.21,  27.01}},
    {"stair_6_p4",    0.05,
     { 15.06,   6.20, -10.61,  35.00,
       -3.97,  42.94,  25.06,
       -1.86,  55.96,  29.19,
       -3.48,  74.63,  28.71,
        1.59,  88.64,  26.16}},
    {"stair_3_p5",    0.05,
     { 15.05,   6.20, -10.61,  35.00,
       -6.55,  84.66,  13.78,
       -3.00,  94.04,  15.17,
        0.20,  79.85,  18.88,
        0.61,  64.87,  17.20}},
    {"stair_3_1_p5",  0.05,
     { 15.05,   6.20, -10.61,  35.00,
       -5.36,  95.46,  15.91,
       -2.43,  79.29,  22.28,
        0.83,  66.85,  21.58,
        0.21,  50.94,   7.93}},
    {"stair_4_p5",    0.05,
     { 15.06,   6.20, -10.61,  35.00,
       -6.36,  78.45,  25.88,
        0.36,  65.00,  23.39,
       -0.72,  46.18,  18.06,
       -5.65,  60.28,  23.27}},
    {"stair_5_p5",    0.05,
     { 15.06,   6.20, -10.61,  35.00,
       -4.96,  65.70,  22.49,
        0.51,  44.52,  21.54,
       -3.40,  59.63,  30.36,
       -0.82,  76.21,  27.01}},
    {"stair_6_p5",    0.05,
     { 15.06,   6.20, -10.61,  35.00,
       -3.97,  42.94,  25.06,
       -1.86,  55.96,  29.19,
       -3.48,  74.63,  28.71,
        1.59,  88.64,  26.16}},
    {"stair_3_p6",    0.05,
     { 15.05,   6.20, -10.61,  35.00,
       -6.55,  84.66,  13.78,
       -3.00,  94.04,  15.17,
        0.20,  79.85,  18.88,
        0.61,  64.87,  17.20}},
    {"stair_3_1_p6",  0.05,
     { 15.05,   6.20, -10.61,  35.00,
       -5.36,  95.46,  15.91,
       -2.43,  79.29,  22.28,
        0.83,  66.85,  21.58,
        0.21,  50.94,   7.93}},
    {"stair_4_p6",    0.05,
     { 15.06,   6.20, -10.61,  35.00,
       -6.36,  78.45,  25.88,
        0.36,  65.00,  23.39,
       -0.72,  46.18,  18.06,
       -5.65,  60.28,  23.27}},
    {"stair_5_p6",    0.05,
     { 15.06,   6.20, -10.61,  35.00,
       -4.96,  65.70,  22.49,
        0.51,  44.52,  21.54,
       -3.40,  59.63,  30.36,
       -0.82,  76.21,  27.01}},
    {"stair_6_p6",    0.05,
     { 15.06,   6.20, -10.61,  35.00,
       -3.97,  42.94,  25.06,
       -1.86,  55.96,  29.19,
       -3.48,  74.63,  28.71,
        1.59,  88.64,  26.16}},
    {"stair_3_p7",    0.05,
     { 15.05,   6.20, -10.61,  35.00,
       -6.55,  84.66,  13.78,
       -3.00,  94.04,  15.17,
        0.20,  79.85,  18.88,
        0.61,  64.87,  17.20}},
    {"stair_3_1_p7",  0.05,
     { 15.05,   6.20, -10.61,  35.00,
       -5.36,  95.46,  15.91,
       -2.43,  79.29,  22.28,
        0.83,  66.85,  21.58,
        0.21,  50.94,   7.93}},
    {"stair_4_p7",    0.05,
     { 15.06,   6.20, -10.61,  35.00,
       -6.36,  78.45,  25.88,
        0.36,  65.00,  23.39,
       -0.72,  46.18,  18.06,
       -5.65,  60.28,  23.27}},
    {"stair_5_p7",    0.05,
     { 15.06,   6.20, -10.61,  35.00,
       -4.96,  65.70,  22.49,
        0.51,  44.52,  21.54,
       -3.40,  59.63,  30.36,
       -0.82,  76.21,  27.01}},
    {"stair_6_p7",    0.05,
     { 15.06,   6.20, -10.61,  35.00,
       -3.97,  42.94,  25.06,
       -1.86,  55.96,  29.19,
       -3.48,  74.63,  28.71,
        1.59,  88.64,  26.16}},
    {"wait",          0.50,
     { 10.00,   3.00,   0.00,   3.00,
        0.00,   0.00,   0.00,
        0.00,   0.00,   0.00,
        0.00,   0.00,   0.00,
        0.00,   0.00,   0.00}},
    {"flex",          0.50,
     {  5.00,  30.00,   0.00,  36.00,
       -2.25,   3.48,   0.97,
       -3.33,   2.10,   1.83,
       -3.02,   2.17,   1.50,
       -2.70,   4.55,   1.32}},
}};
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

  // The motion is written for one joint angle per active joint of the hand model
  const HandDescription& description = get_description(*hand_model);
  for (std::size_t i = 0; i < kMotion.size(); ++i) {
    if (kMotion[i].target_deg.size() != description.active_joint_count) {
      print_line("error", "waypoint %zu (%s) has %zu joint angles, the hand has %zu active joints", i,
                 kMotion[i].label, kMotion[i].target_deg.size(), description.active_joint_count);
      return 1;
    }
  }

  HandManager manager;
  int         exit_code = 0;

  try {
    HandConfig config{argc > 2 ? argv[2] : "can0", side, *hand_model};
    config.auto_home = false;

    Hand hand = manager.create(config);
    hand.connect();

    hand.set_max_effort(1000.0);

    JointPositionConfig controller;
    controller.filter_enabled = true;
    controller.cutoff_freq    = 5.0;
    controller.deadband       = 0.0;
    hand.set_controller_config(controller);

    hand.run();
    hand.home();

    auto next = std::chrono::steady_clock::now();
    JointPositionCommand command(description);

    for (int lap = 1; !g_shutdown.load(); ++lap) {
      for (std::size_t i = 0; i < kMotion.size() && !g_shutdown.load(); ++i) {
        const Waypoint& from = kMotion[i];
        const Waypoint& to   = kMotion[(i + 1) % kMotion.size()];
        const int steps = static_cast<int>(from.dwell_sec * kControlRate + 0.5);

        print_live("lap %d  %-14s  %4.0f ms  %d steps", lap, from.label, from.dwell_sec * 1000.0, steps);

        for (int step = 1; step <= steps && !g_shutdown.load(); ++step) {
          const double alpha = static_cast<double>(step) / steps;

          for (std::size_t j = 0; j < description.active_joint_count; ++j) {
            const double deg = from.target_deg[j] + (to.target_deg[j] - from.target_deg[j]) * alpha;
            command.target[j] = deg * kDegToRad;
          }
          hand.set_command(command);

          next += kStep;
          std::this_thread::sleep_until(next);
        }
      }
    }
    std::printf("\n");

    hand.stop();
  } catch (const Exception& error) {
    std::printf("\n");
    print_line("error", "failed: %s", error.what());
    exit_code = 1;
  }

  return exit_code;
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
