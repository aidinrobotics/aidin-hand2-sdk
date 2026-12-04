// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>
#include <vector>

#include <aidin_hand2/types/description.hpp>
#include <aidin_hand2/types/state.hpp>

namespace aidin_hand2
{

// ---------------------------------- Alert -----------------------------------

// One value to show, computed by the SDK from the rest of Diagnostics
//   Error  Faulted, an actuator issue, a lost hand frame or an actuator off while running
//   Warn   an actuator error code alone, a lost tactile frame or a mean loop period of 3 ms or more
enum class Alert : std::uint8_t {
  None  = 0,
  Warn  = 1,
  Error = 2,
};

// Alert name for logs
[[nodiscard]] constexpr const char* to_string(Alert alert) noexcept
{
  switch (alert) {
    case Alert::None: return "None";
    case Alert::Warn: return "Warn";
    case Alert::Error: return "Error";
  }
  return "Unknown";
}

// ---------------------------- Actuator error code ---------------------------

// What the actuator itself reports, object 0x603F
enum class ActuatorErrorCode : std::uint16_t {
  None = 0x0000,
  OverCurrentError = 0x2310,
  OverVoltageError = 0x3210,
  UnderVoltageError = 0x3220,
  OverTemperatureError = 0x4210,
  CurrentDetectionError = 0x5210,
  SpeedError = 0x7310,
  CommunicationError = 0x7500,
  FollowingError = 0x8611,
  HallSensorError = 0xFF01,
  OverLoadError = 0xFF02,
  PositiveLimitSwitchError = 0xFF03,
  NegativeLimitSwitchError = 0xFF04,
  EmergencySwitchError = 0xFF05,
  Sto1Error = 0xFF06,
  Sto2Error = 0xFF07,
  SerialEncoderChannelAError = 0xFF24,
  SerialEncoderChannelADisconnectedError = 0xFF25,
  SerialEncoderChannelBError = 0xFF26,
  SerialEncoderChannelBDisconnectedError = 0xFF27,
};

// ActuatorErrorCode name for logs
[[nodiscard]] constexpr const char* to_string(ActuatorErrorCode code) noexcept
{
  switch (code) {
    case ActuatorErrorCode::None: return "None";
    case ActuatorErrorCode::OverCurrentError: return "OverCurrentError";
    case ActuatorErrorCode::OverVoltageError: return "OverVoltageError";
    case ActuatorErrorCode::UnderVoltageError: return "UnderVoltageError";
    case ActuatorErrorCode::OverTemperatureError: return "OverTemperatureError";
    case ActuatorErrorCode::CurrentDetectionError: return "CurrentDetectionError";
    case ActuatorErrorCode::SpeedError: return "SpeedError";
    case ActuatorErrorCode::CommunicationError: return "CommunicationError";
    case ActuatorErrorCode::FollowingError: return "FollowingError";
    case ActuatorErrorCode::HallSensorError: return "HallSensorError";
    case ActuatorErrorCode::OverLoadError: return "OverLoadError";
    case ActuatorErrorCode::PositiveLimitSwitchError: return "PositiveLimitSwitchError";
    case ActuatorErrorCode::NegativeLimitSwitchError: return "NegativeLimitSwitchError";
    case ActuatorErrorCode::EmergencySwitchError: return "EmergencySwitchError";
    case ActuatorErrorCode::Sto1Error: return "Sto1Error";
    case ActuatorErrorCode::Sto2Error: return "Sto2Error";
    case ActuatorErrorCode::SerialEncoderChannelAError: return "SerialEncoderChannelAError";
    case ActuatorErrorCode::SerialEncoderChannelADisconnectedError: return "SerialEncoderChannelADisconnectedError";
    case ActuatorErrorCode::SerialEncoderChannelBError: return "SerialEncoderChannelBError";
    case ActuatorErrorCode::SerialEncoderChannelBDisconnectedError: return "SerialEncoderChannelBDisconnectedError";
  }
  return "Unknown";
}

// ------------------------------ Actuator issue ------------------------------

// What the SDK holds against one actuator, until clear_fault(), run() or home()
enum class ActuatorIssue : std::uint8_t {
  None = 0,

  // No data from it after connect
  NoResponse = 1,

  // run(): not operation enabled within 4 s (E503)
  EnableTimeout = 2,

  // Its error or enable loss reached the safety policy limit (E507)
  ErrorLimitReached = 3,

  // Did not confirm the quick stop (E402, E505)
  StopUnconfirmed = 4,

  // Homing steps 1 Enable, 2 Disable and 3 ReEnable did not finish in time
  HomingEnableTimeout = 5,
  HomingDisableTimeout = 6,
  HomingReEnableTimeout = 7,

  // Homing step 6 SetHome reported a homing error
  HomingSetHomeError = 8,

  // Homing step 6 SetHome did not finish in time
  HomingSetHomeTimeout = 9,

  // Its error or enable loss was not cleared, in its recovery time while running or by
  // clear_fault() (E506)
  ErrorClearFailed = 10,
};

// ActuatorIssue name for logs
[[nodiscard]] constexpr const char* to_string(ActuatorIssue issue) noexcept
{
  switch (issue) {
    case ActuatorIssue::None: return "None";
    case ActuatorIssue::NoResponse: return "NoResponse";
    case ActuatorIssue::EnableTimeout: return "EnableTimeout";
    case ActuatorIssue::ErrorLimitReached: return "ErrorLimitReached";
    case ActuatorIssue::StopUnconfirmed: return "StopUnconfirmed";
    case ActuatorIssue::HomingEnableTimeout: return "HomingEnableTimeout";
    case ActuatorIssue::HomingDisableTimeout: return "HomingDisableTimeout";
    case ActuatorIssue::HomingReEnableTimeout: return "HomingReEnableTimeout";
    case ActuatorIssue::HomingSetHomeError: return "HomingSetHomeError";
    case ActuatorIssue::HomingSetHomeTimeout: return "HomingSetHomeTimeout";
    case ActuatorIssue::ErrorClearFailed: return "ErrorClearFailed";
  }
  return "Unknown";
}

// ---------------------------------- Health ----------------------------------

// One actuator, all cleared for an actuator in HandConfig::disabled_actuators
struct ActuatorHealth {
  // Operation enabled, normal to be false while not running
  bool enabled{};

  // What the SDK holds against it
  ActuatorIssue issue{};

  // What it reports itself now
  ActuatorErrorCode actuator_error_code{};
};

struct LoopHealth {
  std::uint64_t cycles{};

  // Cycles that overran the control period, HandDescription::control_period_ms
  std::uint64_t deadline_misses{};

  // Mean cycle-to-cycle gap over the last second, and the last cycle's processing time
  double period_ms{};
  double compute_ms{};
};

// --------------------------------- Diagnostics ------------------------------

// Health of the link, the loop and each actuator, sensor readings are in HandState
// Fixed at the event in Faulted, the last values in Disconnected
struct Diagnostics {
  Diagnostics() = default;

  // Every array at this model's size, so that Hand::get_diagnostics(Diagnostics&) does not allocate
  explicit Diagnostics(const HandDescription& description)
  : actuator_health(description.actuator_count), link_health(description.frame_names.size())
  {
  }

  Alert alert{};

  // What the hand was observed to reach, not what was asked for
  HandLifecycle lifecycle{HandLifecycle::Disconnected};

  HomingState homing_state{HomingState::NotRun};

  // The cause that put the hand in Faulted, 0 while not Faulted
  // For an actuator cause each actuator_health entry shows which one
  std::uint16_t error_code{};

  // Sized actuator_count
  std::vector<ActuatorHealth> actuator_health{};

  // ms between frames of each CAN frame in frame_names order, mean over the last second
  // 0 = never arrived, -1 = none for 100 ms
  std::vector<float> link_health{};

  LoopHealth loop_health{};

  // set_command calls rejected by validation: a NaN or Inf target, or one past the int32 range
  std::uint64_t rejected_command_count{};
};

}  // namespace aidin_hand2
