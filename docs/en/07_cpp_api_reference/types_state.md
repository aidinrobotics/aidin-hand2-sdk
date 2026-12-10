[← C++ API Reference](../07_cpp_api_reference.md) | English | [한국어](../../ko/07_cpp_api_reference/types_state.md)

# `types/state.hpp`

| Symbol | Kind | Description |
|---|---|---|
| [`HandLifecycle`](#handlifecycle-enum) | enum | The 4 lifecycle values of the [`Hand`](hand.md#hand-class) class |
| [`HomingState`](#homingstate-enum) | enum | The homing progress |
| [`SetpointMode`](#setpointmode-enum) | enum | The kind of value sent to the actuators |
| [`CommandSource`](#commandsource-enum) | enum | What controls the robot hand in this cycle |
| [`HandState`](#handstate-struct) | struct | The values that you read with the [`get_state()`](hand.md#handget_state) function |
| [`ActuatorState`](#actuatorstate-struct) | struct | The position, velocity and current of each actuator |
| [`JointState`](#jointstate-struct) | struct | The angle, velocity and estimated torque of each joint |
| [`TactileState`](#tactilestate-class) | class | The raw values of the tactile sensors |
| [`Taxels`](#taxels-class) | class | A view for reading the values of one tactile area |
| [`CommandedState`](#commandedstate-struct) | struct | The command of this cycle and the values sent to the actuators |

The enum values in this document do not change, and a new value uses the next number.

---

## `HandLifecycle` enum

```cpp
enum class HandLifecycle {
  Disconnected = 0,   // Data communication with the robot hand has not started
  Connected    = 1,   // The SDK only receives data and does not transmit (no torque)
  Running      = 2,   // The SDK confirmed that the actuators are enabled and transmits control commands
  Faulted      = 3,   // The SDK stopped communication and control because of an error
};

constexpr const char* to_string(HandLifecycle lifecycle) noexcept;
```

You read the current value with the [`Hand::get_lifecycle()`](hand.md#handget_lifecycle) function and the
[`Diagnostics::lifecycle`](types_diagnostics.md#diagnostics-struct) field. The transitions and the call rules are in
[6.2.2 State transition calls](../06_cpp_usage_guide.md#22-state-transition-calls).

---

## `HomingState` enum

```cpp
enum class HomingState {
  NotRun     = 0,  // Homing has not run. Right after connect(), and after clear_fault() from Faulted
  Succeeded  = 1,  // Homing is done. In Running, set_command() accepts a command
  InProgress = 2,  // Homing is in progress
  Failed     = 3,  // Homing failed
};

constexpr const char* to_string(HomingState state) noexcept;
```

You read it with the [`Diagnostics::homing_state`](types_diagnostics.md#diagnostics-struct) field.

---

## `SetpointMode` enum

```cpp
enum class SetpointMode {
  None             = 0,  // No value sent. A cycle in which source is not Command
  ActuatorPosition = 1,  // Actuator position
  ActuatorEffort   = 2,  // Actuator effort
};

constexpr const char* to_string(SetpointMode mode) noexcept;
```

You read it with the [`CommandedState::setpoint_mode`](#commandedstate-struct) field.

---

## `CommandSource` enum

```cpp
enum class CommandSource {
  None     = 0,  // No value sent (the Connected state, and the Faulted state in which no stop is sent)
  Command  = 1,  // The command passed to set_command()
  Internal = 2,  // The SDK itself: stop, homing, holding the position after run()
};

constexpr const char* to_string(CommandSource source) noexcept;
```

You read it with the [`CommandedState::source`](#commandedstate-struct) field.

---

## `HandState` struct

### `HandState::HandState()`

```cpp
HandState() = default;
explicit HandState(const HandDescription& description);
```

The constructor with the `description` argument sets the length of the arrays to the count field values of the `description` argument.

### Member variables

| Field | Type | Description |
|---|---|---|
| `timestamp` | `std::int64_t` | The time of the cycle that the `get_state()` function read [ns, `CLOCK_REALTIME`] |
| `actuators` | [`ActuatorState`](#actuatorstate-struct) | The position, velocity and current of each actuator |
| `joints` | [`JointState`](#jointstate-struct) | The angle, velocity and estimated torque of each joint |
| `tactile` | [`TactileState`](#tactilestate-class) | The raw values of the tactile sensors |
| `commanded` | [`CommandedState`](#commandedstate-struct) | The command of this cycle and the values sent to the actuators |

The `timestamp` field is an epoch time based on `CLOCK_REALTIME`, and it is `0` when no cycle has been read yet.

---

## `ActuatorState` struct

| Field | Type | Unit | Description |
|---|---|---|---|
| `position_count` | `std::vector<std::int32_t>` | encoder count | The actuator position |
| `velocity_rpm` | `std::vector<std::int32_t>` | rpm | The actuator velocity |
| `current_mA` | `std::vector<std::int16_t>` | mA | The actuator current |

The length of each array is the `actuator_count` field value (16) of the [`HandDescription`](types_description.md#handdescription-struct) struct, and the order follows the `actuator_names` field.

---

## `JointState` struct

| Field | Type | Unit | Description |
|---|---|---|---|
| `position_rad` | `std::vector<double>` | rad | The joint angle |
| `velocity_rad_s` | `std::vector<double>` | rad/s | The joint velocity<br>Includes `joint4`, the passive joint |
| `effort_Nm` | `std::vector<double>` | N·m | The estimated torque of an active joint<br>`joint4`: NaN |

The length of each array is the `joint_count` field value (21) of the [`HandDescription`](types_description.md#handdescription-struct) struct, and the order follows the `joint_names` field.

The `effort_Nm` field is a value that the SDK calculates from the actuator current. It does not reflect the loss and the friction of the
actuators, so it can differ from the actual joint torque.

---

## `TactileState` class

```cpp
class TactileState {
 public:
  TactileState() = default;
  explicit TactileState(const HandDescription& description);

  Taxels operator[](TactileArea area) const&;
  Taxels operator[](Finger finger) const&;

  [[nodiscard]] std::size_t size() const noexcept;
  [[nodiscard]] const std::int32_t* begin() const& noexcept;
  [[nodiscard]] const std::int32_t* end() const& noexcept;
};
```

The values of a `TactileState` object are, for each taxel, the raw value that the SDK received from the sensor, with no unit and no normalization.
When you set a bias with the [`Hand::set_tactile_bias()`](hand.md#handset_tactile_bias) function, each value is the raw value minus the bias of
that taxel, and it can be negative. The [`Hand::get_tactile_bias()`](hand.md#handget_tactile_bias) function also returns the bias as a
`TactileState` object.

A `TactileState` object stores the taxel values in the order of the `tactile_areas` field of the
[`HandDescription`](types_description.md#handdescription-struct) struct, and the number of values is the `taxel_count` field value (143). You read the values by specifying one tactile area at a time.

| What you read | Code | Result |
|---|---|---|
| One area | `state.tactile[ah2::TactileArea::Index]` | The [`Taxels`](#taxels-class) object of the specified area |
| One value | `state.tactile[ah2::TactileArea::Index][7]` | A `std::int32_t` value |
| Every value | `for (std::int32_t value : state.tactile)` | Once per taxel, in the order of the `tactile_areas` field |
| The number of values | `state.tactile.size()` | The value of the `taxel_count` field |

When you specify an area that the model does not have, the object returns an empty `Taxels` object. The index inside an area is the same as the number in the figure of
[1.3 Tactile sensors](../01_specification.md#3-tactile-sensors).

The tactile areas in one `HandState` object can hold values from moments up to 10 ms apart.

---

## `Taxels` class

```cpp
class Taxels {
 public:
  std::int32_t operator[](std::size_t index) const;

  [[nodiscard]] std::size_t size() const noexcept;
  [[nodiscard]] const std::int32_t* begin() const noexcept;
  [[nodiscard]] const std::int32_t* end() const noexcept;
};
```

A read-only view for reading the values of one tactile area from a [`TactileState`](#tactilestate-class) object. The
`TactileState::operator[]` function returns it.

| Member | Result |
|---|---|
| `operator[]` | The value of taxel `index` in the area<br>The `index` argument is greater than or equal to the return value of the `size()` function: E110 exception |
| `size()` | The number of taxels in the area<br>An area that the model does not have: `0` |
| `begin()`, `end()` | Iterators that read the taxel values of the area once each, in order, in a range-based for loop |

A `Taxels` object does not copy the values, and it points at the values of the `TactileState` object. In the following cases, you cannot use a
`Taxels` object that you got earlier from the `TactileState` object.

- The `TactileState` object is destroyed
- You assign other values to the `TactileState` object, or you move the `TactileState` object
- The [`Hand::get_state(HandState& out)`](hand.md#handget_state) function changed the array length

---

## `CommandedState` struct

| Field | Type | Description |
|---|---|---|
| `command_mode` | [`CommandMode`](types_command.md#commandmode-enum) | The kind of command struct |
| `target` | `std::vector<double>` | The value of the `target` field of the command<br>Joint command: length `active_joint_count`, in active joint order<br>Actuator command: length `actuator_count`, in actuator order<br>`Idle`: length 0 |
| `setpoint_mode` | [`SetpointMode`](#setpointmode-enum) | The kind of value in the `setpoint` field |
| `setpoint` | `std::vector<double>` | The target value that the SDK calculated from the command and sent to the actuators (the actuator position or effort)<br>Length: `actuator_count`<br>Order: actuator order |
| `source` | [`CommandSource`](#commandsource-enum) | What controls the robot hand in this cycle |

The length fields (`active_joint_count` and `actuator_count`) are in the [`HandDescription`](types_description.md#handdescription-struct)
struct. The units of the `target` and `setpoint` fields are in the table below.

When the `source` field value is `Command`, each field holds the following values according to the kind of command.

| Command passed | `command_mode` | `target` | `setpoint_mode` | `setpoint` |
|---|---|---|---|---|
| [`JointPositionCommand`](types_command.md#jointpositioncommand-struct) | `JointPosition` | The active joint angles projected into the workspace [rad] | `ActuatorPosition` | The actuator position [encoder count] |
| [`JointImpedanceCommand`](types_command.md#jointimpedancecommand-struct) | `JointImpedance` | The active joint angles projected into the workspace [rad] | `ActuatorEffort` | The actuator effort [0.1% of rated current] |
| [`ActuatorPositionCommand`](types_command.md#actuatorpositioncommand-struct) | `ActuatorPosition` | The actuator position [encoder count] | `ActuatorPosition` | The actuator position [encoder count] |
| [`ActuatorEffortCommand`](types_command.md#actuatoreffortcommand-struct) | `ActuatorEffort` | The actuator effort [0.1% of rated current] | `ActuatorEffort` | The actuator effort [0.1% of rated current] |
| [`Idle`](types_command.md#idle-struct) | `Idle` | Empty | `ActuatorEffort` | All `0` |

When the `source` field value is not `Command`, the `command_mode` field keeps the kind of the last command, the `setpoint_mode` field is `None`, and the `target` and `setpoint` fields are all NaN.
