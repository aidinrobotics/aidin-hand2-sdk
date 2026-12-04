// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include <aidin_hand2/types/command.hpp>
#include <aidin_hand2/types/description.hpp>
#include <aidin_hand2/types/error.hpp>
#include <aidin_hand2/types/error_codes.hpp>

namespace aidin_hand2
{

namespace detail
{
struct TactileStateAccess;
}  // namespace detail

// -------------------------------- Lifecycle ---------------------------------

// Connected observes with nothing sent and no torque, Running is under control
// stop() returns to Connected once the actuators confirm the quick stop
// Faulted is a stop the SDK made on an error, left through clear_fault() or disconnect()
enum class HandLifecycle {
  Disconnected = 0,
  Connected    = 1,
  Running      = 2,
  Faulted      = 3,
};

// HandLifecycle name for logs
[[nodiscard]] constexpr const char* to_string(HandLifecycle lifecycle) noexcept
{
  switch (lifecycle) {
    case HandLifecycle::Disconnected: return "Disconnected";
    case HandLifecycle::Connected: return "Connected";
    case HandLifecycle::Running: return "Running";
    case HandLifecycle::Faulted: return "Faulted";
  }
  return "Unknown";
}

// ---------------------------------- Homing ----------------------------------

enum class HomingState {
  NotRun     = 0,
  Succeeded  = 1,
  InProgress = 2,
  Failed     = 3,
};

// HomingState name for logs
[[nodiscard]] constexpr const char* to_string(HomingState state) noexcept
{
  switch (state) {
    case HomingState::NotRun: return "NotRun";
    case HomingState::Succeeded: return "Succeeded";
    case HomingState::InProgress: return "InProgress";
    case HomingState::Failed: return "Failed";
  }
  return "Unknown";
}

// ------------------------------- Observation --------------------------------

// Each sized actuator_count, in actuator_names order
struct ActuatorState {
  std::vector<std::int32_t> position_count{};
  std::vector<std::int32_t> velocity_rpm{};
  std::vector<std::int16_t> current_mA{};
};

// Joint angles, velocities and estimated torques from the actuator readings, each sized joint_count
// Effort is from current_mA and the motor torque constant only
// The passive q4 of each digit follows its q3 in velocity and is NaN in effort
struct JointState {
  std::vector<double> position_rad{};
  std::vector<double> velocity_rad_s{};
  std::vector<double> effort_Nm{};
};

// A read-only view of one tactile area inside a TactileState
// Valid until that TactileState is destroyed, assigned, moved or resized by Hand::get_state(out)
class Taxels
{
 public:
  // Throws E110 for an index at or past size()
  std::int32_t operator[](std::size_t index) const
  {
    if (index >= size_) {
      throw Exception(error_code::kTaxelIndexInvalid, std::string("cannot read tactile: ") + to_string(area_) +
                                                          " has " + std::to_string(size_) + " taxels, asked for " +
                                                          std::to_string(index));
    }
    return data_[index];
  }

  [[nodiscard]] std::size_t size() const noexcept { return size_; }
  [[nodiscard]] const std::int32_t* begin() const noexcept { return data_; }
  [[nodiscard]] const std::int32_t* end() const noexcept { return data_ + size_; }

 private:
  Taxels(const std::int32_t* data, std::size_t size, TactileArea area) noexcept
  : data_(data), size_(size), area_(area)
  {
  }

  const std::int32_t* data_;
  std::size_t size_;
  TactileArea area_;

  friend class TactileState;
};

// Raw sensor values, no unit and no normalization
// After Hand::set_tactile_bias(), the difference from the bias
// One buffer of taxel_count values in tactile_areas order, read one area at a time
// A temporary gives no view, so read it from a HandState kept in a variable
class TactileState
{
 public:
  TactileState() = default;

  explicit TactileState(const HandDescription& description)
  : values_(description.taxel_count), areas_(areas_of(description))
  {
  }

  // Empty for an area the hand does not have, and for every area once the buffer is moved out
  Taxels operator[](TactileArea area) const&
  {
    const auto slot = static_cast<std::size_t>(area);
    if (slot >= areas_.size() || areas_[slot].start + areas_[slot].count > values_.size()) {
      return Taxels(values_.data(), 0, area);
    }
    return Taxels(values_.data() + areas_[slot].start, areas_[slot].count, area);
  }

  // The area of the same name
  Taxels operator[](Finger finger) const& { return (*this)[static_cast<TactileArea>(finger)]; }

  Taxels operator[](TactileArea area) const&& = delete;
  Taxels operator[](Finger finger) const&& = delete;

  // taxel_count
  [[nodiscard]] std::size_t size() const noexcept { return values_.size(); }

  // Every taxel once, in tactile_areas order
  [[nodiscard]] const std::int32_t* begin() const& noexcept { return values_.data(); }
  [[nodiscard]] const std::int32_t* end() const& noexcept { return values_.data() + values_.size(); }

  const std::int32_t* begin() const&& = delete;
  const std::int32_t* end() const&& = delete;

 private:
  struct Area {
    std::size_t start{};
    std::size_t count{};
  };

  // One per TactileArea value up to Palm, the last, count 0 for an area the hand does not have
  using Areas = std::array<Area, static_cast<std::size_t>(TactileArea::Palm) + 1>;

  // Each listed area starts where the one before it ends, cut short at taxel_count
  static Areas areas_of(const HandDescription& description)
  {
    Areas areas{};
    std::size_t start = 0;
    const std::size_t listed = std::min(description.tactile_areas.size(), description.tactile_area_sizes.size());
    for (std::size_t i = 0; i < listed; ++i) {
      const auto slot = static_cast<std::size_t>(description.tactile_areas[i]);
      const std::size_t room = start < description.taxel_count ? description.taxel_count - start : 0;
      if (slot < areas.size()) areas[slot] = Area{start, std::min(description.tactile_area_sizes[i], room)};
      start += description.tactile_area_sizes[i];
    }
    return areas;
  }

  std::vector<std::int32_t> values_{};
  Areas areas_{};

  friend struct detail::TactileStateAccess;
};

// ------------------------------- Command echo -------------------------------

// The setpoint kind sent to each actuator, fixed values, a new kind takes the next number
enum class SetpointMode {
  None             = 0,
  ActuatorPosition = 1,
  ActuatorEffort   = 2,
};

// SetpointMode name for logs
[[nodiscard]] constexpr const char* to_string(SetpointMode mode) noexcept
{
  switch (mode) {
    case SetpointMode::None: return "None";
    case SetpointMode::ActuatorPosition: return "ActuatorPosition";
    case SetpointMode::ActuatorEffort: return "ActuatorEffort";
  }
  return "Unknown";
}

// What controlled the hand this cycle, fixed values
//   None      nothing sent, the lifecycle is Connected or Faulted
//   Command   the received command
//   Internal  the SDK itself: quick stop, homing, the hold after run(), or the idle before homing
enum class CommandSource {
  None     = 0,
  Command  = 1,
  Internal = 2,
};

// CommandSource name for logs
[[nodiscard]] constexpr const char* to_string(CommandSource source) noexcept
{
  switch (source) {
    case CommandSource::None: return "None";
    case CommandSource::Command: return "Command";
    case CommandSource::Internal: return "Internal";
  }
  return "Unknown";
}

// target is what the command asked for, as long as that command's target, empty for Idle
// setpoint is what each actuator was sent, encoder count or 0.1% of rated current, sized actuator_count
// Both are NaN unless source is Command
struct CommandedState {
  CommandMode command_mode{CommandMode::Idle};
  std::vector<double> target{};
  SetpointMode setpoint_mode{SetpointMode::None};
  std::vector<double> setpoint{};
  CommandSource source{CommandSource::None};
};

// -------------------------------- Hand state --------------------------------

// timestamp is CLOCK_REALTIME ns, stamped once per cycle whether or not a frame arrived
// It stops advancing in Faulted, and 0 = unset
// Tactile areas in one HandState may be up to one tactile period apart, each board sending on its own
struct HandState {
  HandState() = default;

  // Every array at this model's size, so that Hand::get_state(HandState&) does not allocate
  explicit HandState(const HandDescription& description) : tactile(description)
  {
    actuators.position_count.resize(description.actuator_count);
    actuators.velocity_rpm.resize(description.actuator_count);
    actuators.current_mA.resize(description.actuator_count);
    joints.position_rad.resize(description.joint_count);
    joints.velocity_rad_s.resize(description.joint_count);
    joints.effort_Nm.resize(description.joint_count);
    commanded.target.reserve(std::max(description.active_joint_count, description.actuator_count));
    commanded.setpoint.resize(description.actuator_count);
  }

  std::int64_t timestamp{};
  ActuatorState actuators{};
  JointState joints{};
  TactileState tactile{};
  CommandedState commanded{};
};

}  // namespace aidin_hand2
