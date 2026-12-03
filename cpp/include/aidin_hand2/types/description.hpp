// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <cstddef>
#include <optional>
#include <string>
#include <string_view>

namespace aidin_hand2
{

// --------------------------------- Constants --------------------------------

// Fixed structural constants of the AIDIN Hand Gen2
inline constexpr std::size_t kActuatorCount          = 16;
inline constexpr std::size_t kJointCount             = 21;
inline constexpr std::size_t kActiveJointCount       = 16;

// The passive q4 of each digit
inline constexpr std::size_t kPassiveJointCount      = 5;

// Fingertip positions as xyz
inline constexpr std::size_t kTaskCount              = 15;

// Thumb 6-D pose with 4 fingertip positions
inline constexpr std::size_t kOrientedTaskCount      = 18;

inline constexpr std::size_t kFingerCount            = 5;
inline constexpr std::size_t kTactileTaxelsPerFinger = 17;
inline constexpr std::size_t kPalmTactileCount       = 58;
inline constexpr std::size_t kPalm1UpperCount        = 20;
inline constexpr std::size_t kPalm1LowerCount        = 20;
inline constexpr std::size_t kPalm2Count             = 18;

// ----------------------------------- Enums ----------------------------------

enum class HandSide {
  Left  = 0,
  Right = 1,
};

enum class Finger {
  Thumb  = 0,
  Index  = 1,
  Middle = 2,
  Ring   = 3,
  Baby   = 4,
};

// -------------------------------- Hand model --------------------------------

// The robot hand's model, given with the hand
enum class HandModel {
  Gen2  = 0,
  Gen2B = 1,
};

// HandModel name for launch arguments and settings
[[nodiscard]] constexpr const char* to_string(HandModel model) noexcept
{
  switch (model) {
    case HandModel::Gen2: return "gen2";
    case HandModel::Gen2B: return "gen2b";
  }
  return "unknown";
}

// "gen2" or "gen2b" in any letter case, nullopt for anything else
[[nodiscard]] constexpr std::optional<HandModel> parse_hand_model(std::string_view text) noexcept
{
  const auto matches = [text](std::string_view name) {
    if (text.size() != name.size()) return false;
    for (std::size_t i = 0; i < name.size(); ++i) {
      const char lower =
          (text[i] >= 'A' && text[i] <= 'Z') ? static_cast<char>(text[i] - 'A' + 'a') : text[i];
      if (lower != name[i]) return false;
    }
    return true;
  };
  if (matches("gen2")) return HandModel::Gen2;
  if (matches("gen2b")) return HandModel::Gen2B;
  return std::nullopt;
}

// --------------------------------- Hand info --------------------------------

// What the hand reports about itself, read on connect() and kept after disconnect()
// Empty or nullopt when the hand does not report it
struct HandInfo {
  std::string serial_number{};

  // The master board firmware
  std::string firmware_version{};

  std::optional<HandModel> hand_model{};
};

}  // namespace aidin_hand2
