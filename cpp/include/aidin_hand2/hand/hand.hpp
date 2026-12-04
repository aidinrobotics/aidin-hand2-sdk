// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <memory>
#include <vector>

#include <aidin_hand2/export.hpp>
#include <aidin_hand2/types/command.hpp>
#include <aidin_hand2/types/config.hpp>
#include <aidin_hand2/types/diagnostics.hpp>
#include <aidin_hand2/types/description.hpp>
#include <aidin_hand2/types/state.hpp>

namespace aidin_hand2
{

class HandCore;

// Non-owning handle to one hand; HandManager owns the resources
class AIDIN_HAND2_EXPORT Hand {
 public:
  Hand(const Hand&) = delete;
  Hand& operator=(const Hand&) = delete;
  Hand(Hand&&) noexcept = default;
  Hand& operator=(Hand&&) noexcept = default;
  ~Hand() = default;

  // ------------------------------- Connection -------------------------------

  // Open the CAN socket and wait up to 10 s for the hand's frames, nothing is sent (blocking)
  // run(), home() and clear_fault() within 1 s of it wait out the rest of that second
  void connect();

  // Stop the actuators if needed and close the CAN socket (blocking)
  void disconnect();

  // Clear the actuator errors back to Connected, reopening first from Faulted (blocking)
  // From Faulted homing is needed again
  void clear_fault();

  // -------------------------------- Operation -------------------------------

  // Enable the actuators, holding where they are until the first command (blocking)
  void run();

  // Quick stop the actuators and return to Connected (blocking)
  void stop();

  // Hard stop homing (blocking)
  void home();

  // Hard stop homing (non-blocking)
  void start_homing();

  // True while a homing sequence is running
  [[nodiscard]] bool is_homing() const;

  // -------------------------------- Command ---------------------------------

  // Latch a new target and switch to that controller
  // A target of another length than the model's is refused with E109, the previous command staying
  void set_command(const Idle& command);
  void set_command(const JointPositionCommand& command);
  void set_command(const JointImpedanceCommand& command);
  void set_command(const ActuatorPositionCommand& command);
  void set_command(const ActuatorEffortCommand& command);

  // The mode of the command last latched, by set_command() or by the SDK
  [[nodiscard]] CommandMode get_command_mode() const;

  // --------------------------------- Config ---------------------------------

  // Cap the actuator current, 0.1% of rated, 0-2000, one value or actuator_count values (E109 otherwise)
  void set_max_effort(double limit);
  void set_max_effort(const std::vector<double>& limit);

  // The max effort in effect from the next cycle on, after the clamp, actuator_count values
  [[nodiscard]] std::vector<double> get_max_effort() const;

  // Set the joint position filter or the joint impedance gains
  void set_controller_config(const JointPositionConfig& config);
  void set_controller_config(const JointImpedanceConfig& config);

  // The config in effect from the next cycle on
  [[nodiscard]] JointPositionConfig get_joint_position_config() const;
  [[nodiscard]] JointImpedanceConfig get_joint_impedance_config() const;

  // -------------------------------- Tactile ---------------------------------

  // Make the current tactile values zero from the next cycle on (non-blocking)
  void set_tactile_bias();

  // Report the raw tactile values again from the next cycle on (non-blocking)
  void reset_tactile_bias();

  // The reading set_tactile_bias() took, all zero when none is set
  [[nodiscard]] TactileState get_tactile_bias() const;

  // ------------------------------ Observation -------------------------------

  // What the hand was observed to reach, the same as get_diagnostics().lifecycle
  [[nodiscard]] HandLifecycle get_lifecycle() const;

  // Last observed actuator, joint, tactile and commanded state
  [[nodiscard]] HandState get_state() const;

  // The same into out, without allocating once out has this model's sizes (HandState(description))
  void get_state(HandState& out) const;

  // Alert, lifecycle, homing, and the health of the link, the loop and each actuator
  [[nodiscard]] Diagnostics get_diagnostics() const;

  // The same into out, without allocating once out has this model's sizes (Diagnostics(description))
  void get_diagnostics(Diagnostics& out) const;

  // What the hand reported about itself on connect()
  [[nodiscard]] HandInfo get_hand_info() const;

  // The layout of this hand's model, also after destroy()
  [[nodiscard]] const HandDescription& get_description() const;

 private:
  Hand(std::weak_ptr<HandCore> core, HandSide side, const HandDescription* description);

  std::weak_ptr<HandCore> core_;

  // For the "[left] " of a failure, which may come after the core is gone
  HandSide side_;

  // From get_description(HandModel), which lives as long as the program
  const HandDescription* description_;

  friend class HandManager;
};

}  // namespace aidin_hand2
