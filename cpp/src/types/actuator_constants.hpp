#pragma once

namespace aidin_hand2
{

// One hand model's actuators, the same on every actuator
struct ActuatorConstants {
  // Encoder count per motor turn
  double count_per_revolution;

  double torque_constant_Nm_per_A;

  // Current at effort 1000, the drive setting
  double rated_current_mA;

  // On the motor shaft
  double motor_inertia_kg_m2;
};

// The least position target a command gets, off the hard stop at count 0
constexpr int kMinTargetCount = 1000;

}  // namespace aidin_hand2
