[← C++ API Reference](../07_cpp_api_reference.md) | English | [한국어](../../ko/07_cpp_api_reference/types_state.md)

# `types/state.hpp`

| Symbol | Kind | Description |
|---|---|---|
| [`HandLifecycle`](#enum-handlifecycle) | enum | The 5 states of a [`Hand`](hand.md#hand) |
| [`HomingState`](#enum-homingstate) | enum | Origin state |
| [`ActuatorFault`](#enum-actuatorfault) | enum | Actuator error code |
| [`CommandSource`](#enum-commandsource) | enum | What controlled the robot hand this cycle |
| [`OutputType`](#enum-outputtype) | enum | The kind of the `controller_output` value |
| [`HandState`](#handstate) | struct | What [`get_state()`](hand.md#handget_state) returns |
| [`ActuatorState`](#actuatorstate) | struct | Position, velocity and current of the 16 actuators |
| [`JointState`](#jointstate) | struct | Angle, velocity and estimated torque of the 21 joints |
| [`TactileState`](#tactilestate) | struct | Tactile sensor values |
| [`CommandedState`](#commandedstate) | struct | Command input and output of this cycle |
| [`ActuatorHealth`](#actuatorhealth) | struct | Per-actuator enable and fault |

## enum `HandLifecycle`

```cpp
enum class HandLifecycle {
  Disconnected,   // CAN socket not open
  Connected,      // receiving frames, but no torque and no TX
  Running,        // under control
  Stopped,        // halted by stop()
  Faulted,        // halted by a communication error or a control and communication loop exception
};

constexpr const char* to_string(HandLifecycle lifecycle) noexcept;
```

[`Diagnostics::lifecycle`](types_diagnostics.md#diagnostics) is the observed value, not the value that you requested.
Transitions and calling rules are in the [C++ usage guide](../06_cpp_usage_guide.md#22-state-transition-calls).

## enum `HomingState`

```cpp
enum class HomingState {
  NotRun     = 0,  // not done yet: right after create, and after reconnect
  Succeeded  = 1,  // origin established. Only here do motion commands pass
  InProgress = 2,  // running
  Failed     = 3,  // failed
};

constexpr const char* to_string(HomingState state) noexcept;
```

Read through `Diagnostics::homing_state`.

## enum `ActuatorFault`

```cpp
enum class ActuatorFault : std::uint16_t {
  None                     = 0x0000,
  OverCurrentError         = 0x2310,
  OverVoltageError         = 0x3210,
  UnderVoltageError        = 0x3220,
  OverTemperatureError     = 0x4210,
  CurrentDetectionError    = 0x5210,
  SpeedError               = 0x7310,
  CommunicationError       = 0x7500,
  FollowingError           = 0x8611,
  HallSensorError          = 0xFF01,
  OverLoadError            = 0xFF02,
  PositiveLimitSwitchError = 0xFF03,
  NegativeLimitSwitchError = 0xFF04,
  EmergencySwitchError     = 0xFF05,
  Sto1Error                = 0xFF06,
  Sto2Error                = 0xFF07,
  SerialEncoderChannelAError             = 0xFF24,
  SerialEncoderChannelADisconnectedError = 0xFF25,
  SerialEncoderChannelBError             = 0xFF26,
  SerialEncoderChannelBDisconnectedError = 0xFF27,
};

constexpr const char* to_string(ActuatorFault fault) noexcept;
```

The actuator's `0x603F` error code. The SDK does not stop by itself when a fault appears, and indices
listed in `disabled_actuators` are never reported. The log line and what to do when a fault is
reported are in [E504 in Error messages](../13_error_messages.md#6-e5xx-hardwarefault).

## enum `CommandSource`

```cpp
enum class CommandSource {
  None     = 0,  // nothing controls the hand. The lifecycle is Connected or Faulted
  Command  = 1,  // the received command
  Internal = 2,  // the SDK itself: quick stop, homing, or the idle held before homing
};

constexpr const char* to_string(CommandSource source) noexcept;
```

Read through the [`CommandedState::selected_source`](#commandedstate) field.

## enum `OutputType`

```cpp
enum class OutputType {
  None             = 0,  // no value. The cycle did not apply the command
  ActuatorPosition = 1,  // actuator position
  ActuatorEffort   = 2,  // actuator effort
};

constexpr const char* to_string(OutputType type) noexcept;
```

Read through the [`CommandedState::controller_output_type`](#commandedstate) field. Each value stays
fixed, and a new kind takes the next number.

## `HandState`

| Field | Type | Description |
|---|---|---|
| `timestamp` | `std::int64_t` | The time of that cycle |
| `actuators` | [`ActuatorState`](#actuatorstate) | Position, velocity and current of the 16 actuators |
| `joints` | [`JointState`](#jointstate) | Angle, velocity and estimated torque of the 21 joints |
| `tactile` | [`TactileState`](#tactilestate) | Tactile sensor values |
| `commanded` | [`CommandedState`](#commandedstate) | Command input and output of this cycle |

`timestamp` is in `CLOCK_REALTIME` epoch ns, and `0` means there is no value yet. It is for lining
up with rosbag or a ROS `header.stamp`. Use `Diagnostics::last_period_ms` to measure the period.

## `ActuatorState`

| Field | Type | Unit |
|---|---|---|
| `position_count` | `std::array<std::int32_t, kActuatorCount>` | encoder count |
| `velocity_rpm` | `std::array<std::int32_t, kActuatorCount>` | rpm |
| `current_mA` | `std::array<std::int16_t, kActuatorCount>` | mA |

## `JointState`

| Field | Type | Unit | Description |
|---|---|---|---|
| `position_rad` | `std::array<double, kJointCount>` | rad | Angles of the 21 joints |
| `velocity_rad_s` | `std::array<double, kJointCount>` | rad/s | Velocities of the 21 joints, the passive joint4 included |
| `effort_Nm` | `std::array<double, kJointCount>` | N·m | Estimated torque of the active joints. NaN on joint4 |

`effort_Nm` is the joint torque estimated from the actuator current (`current_mA`) with the motor
torque constant. It leaves out transmission losses and friction, so it can differ from the actual
joint torque. The passive joint4 has no effort and reads NaN.

## `TactileState`

| Field | Type | Description |
|---|---|---|
| `fingers` | `std::array<std::array<std::int32_t, kTactileTaxelsPerFinger>, kFingerCount>` | Outer index is [`Finger`](types_description.md#enum-finger) |
| `palm` | `std::array<std::int32_t, kPalmTactileCount>` | palm1 upper 20 + lower 20 + palm2 18 |

The values are the raw values of the sensors. After a bias is set with
[`Hand::set_tactile_bias()`](hand.md#handset_tactile_bias), the values are the difference from
the bias and can be negative.
[`Hand::get_tactile_bias()`](hand.md#handget_tactile_bias) returns the bias in this type too.

## `CommandedState`

| Field | Type | Description |
|---|---|---|
| `controller_input_mode` | [`CommandMode`](types_command.md#enum-commandmode) | The kind of the last command received |
| `controller_input` | `std::array<double, kActuatorCount>` | The `target` of the last command received |
| `controller_output_type` | [`OutputType`](#enum-outputtype) | The kind of the `controller_output` value |
| `controller_output` | `std::array<double, kActuatorCount>` | The final value sent to the robot hand, converted from the command (an actuator position or effort) |
| `selected_source` | [`CommandSource`](#enum-commandsource) | What controlled the robot hand this cycle |

The unit and order of the `controller_input` field follow the `controller_input_mode` field: rad
for the 16 active joints for a joint command, and encoder count or 0.1% of rated current for the 16
actuators for an actuator command. For `Idle`, the field is all NaN. The `controller_output` field
is in actuator order, and its unit follows the `controller_output_type` field: encoder count for
`ActuatorPosition` and 0.1% of rated current for `ActuatorEffort`.

When `selected_source` is not `Command`, the cycle did not apply the command. The
`controller_input_mode` field then keeps the kind of the command, the `controller_output_type`
field is `None`, and the `controller_input` and `controller_output` fields are all NaN.

## `ActuatorHealth`

| Field | Type | Description |
|---|---|---|
| `enabled` | `std::array<bool, kActuatorCount>` | Whether the actuator is enabled |
| `fault` | `std::array<ActuatorFault, kActuatorCount>` | Actuator error code |

---
