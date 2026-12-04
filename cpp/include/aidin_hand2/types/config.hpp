// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <string>
#include <utility>
#include <vector>

#include <aidin_hand2/types/description.hpp>
#include <aidin_hand2/types/error.hpp>
#include <aidin_hand2/types/error_codes.hpp>

namespace aidin_hand2
{

// ------------------------------ Connection mode -----------------------------

// The frames the SDK uses, hand being the actuator side
// They decide when connect() succeeds, when the link is lost and what alert reads
enum class ConnectionMode {
  HandAndTactile = 0,

  // Tactile frames are ignored, for a hand without tactile sensors or with them off
  HandOnly = 1,

  // No actuator is controlled, run() and home() are refused with E104
  TactileOnly = 2,
};

// ConnectionMode name for launch arguments and settings
[[nodiscard]] constexpr const char* to_string(ConnectionMode mode) noexcept
{
  switch (mode) {
    case ConnectionMode::HandAndTactile: return "hand_and_tactile";
    case ConnectionMode::HandOnly: return "hand_only";
    case ConnectionMode::TactileOnly: return "tactile_only";
  }
  return "unknown";
}

// ------------------------------- Safety policy ------------------------------

// How strictly the SDK treats actuator errors and lost tactile frames
//   LooseSafe   clears every actuator error and never stops, for development and hardware checks
//   Safe        clears only UnderVoltage at run() and home(), stops at the 3rd error of a run
//   StrictSafe  clears none at run() and home(), stops at the 3rd error, UnderVoltage counted
// An enable lost while running counts as an error
// For the tactile frames
//   LooseSafe   connect() does not wait for them, and a missing one is a warning
//   Safe        connect() waits for every one, and one lost later is a warning
//   StrictSafe  as Safe, but one lost while running stops the hand
// TactileOnly reads whatever tactile frames arrive, whatever the policy
enum class SafetyPolicy {
  LooseSafe  = 0,
  Safe       = 1,
  StrictSafe = 2,
};

// SafetyPolicy name for launch arguments and settings
[[nodiscard]] constexpr const char* to_string(SafetyPolicy policy) noexcept
{
  switch (policy) {
    case SafetyPolicy::LooseSafe: return "loose_safe";
    case SafetyPolicy::Safe: return "safe";
    case SafetyPolicy::StrictSafe: return "strict_safe";
  }
  return "unknown";
}

// ------------------------------- Hand config --------------------------------

struct HandConfig {
  // Throws E101, E102 or E103 of the error message table
  HandConfig(std::string interface_name, HandSide hand_side, HandModel hand_model)
  : interface_name(std::move(interface_name)), hand_side(hand_side), hand_model(hand_model)
  {
    if (this->interface_name.empty()) {
      throw Exception(error_code::kInterfaceNameEmpty,
                      "cannot create HandConfig: interface_name must not be empty");
    }
    if (hand_side != HandSide::Left && hand_side != HandSide::Right) {
      throw Exception(error_code::kHandSideInvalid,
                      "cannot create HandConfig: hand_side must be HandSide::Left or HandSide::Right");
    }
    if (hand_model != HandModel::Gen2 && hand_model != HandModel::Gen2B) {
      throw Exception(error_code::kHandModelInvalid,
                      "cannot create HandConfig: hand_model must be HandModel::Gen2 or HandModel::Gen2B");
    }
  }

  // "can0", or "auto" to scan for this hand's channel
  std::string interface_name;
  HandSide    hand_side;
  HandModel   hand_model;

  bool auto_home{true};

  // -1 = unset
  int rt_cpu_affinity{-1};

  std::vector<int> disabled_actuators{};

  ConnectionMode connection_mode{ConnectionMode::HandAndTactile};
  SafetyPolicy   hand_safety_policy{SafetyPolicy::Safe};
  SafetyPolicy   tactile_safety_policy{SafetyPolicy::Safe};
};

// ---------------------------- Controller config -----------------------------

// Runtime settable with set_controller_config(), each in effect from the next cycle on

struct JointPositionConfig {
  bool filter_enabled{true};

  // Hz
  double cutoff_freq{10.0};

  // rad
  double deadband{0.000873};
};

struct JointImpedanceConfig {
  // Sized by the hand: JointImpedanceConfig config(hand.get_description()), or get_joint_impedance_config()
  JointImpedanceConfig() = delete;

  // The model default, 0.8 on every active joint
  explicit JointImpedanceConfig(const HandDescription& description) : stiffness(description.active_joint_count, 0.8) {}

  // Per active joint, in the order of JointImpedanceCommand::target
  // 0..1, 1 = the joint's hard stiffness
  std::vector<double> stiffness{};

  // Target low-pass, the joint position controller's without the deadband
  bool filter_enabled{true};

  // Hz
  double cutoff_freq{10.0};
};

}  // namespace aidin_hand2
