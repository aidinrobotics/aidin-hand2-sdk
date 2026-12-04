[← C++ API Reference](../07_cpp_api_reference.md) | English | [한국어](../../ko/07_cpp_api_reference/types_state.md)

# `types/state.hpp`

| Symbol | Kind | Description |
|---|---|---|
| [`HandLifecycle`](#enum-handlifecycle) | enum | The 4 states of a [`Hand`](hand.md#hand) |
| [`HomingState`](#enum-homingstate) | enum | Origin state |
| [`SetpointMode`](#enum-setpointmode) | enum | The kind of value sent to the actuators |
| [`CommandSource`](#enum-commandsource) | enum | What controlled the robot hand this cycle |
| [`HandState`](#handstate) | struct | What [`get_state()`](hand.md#handget_state) returns |
| [`ActuatorState`](#actuatorstate) | struct | Position, velocity and current of each actuator |
| [`JointState`](#jointstate) | struct | Angle, velocity and estimated torque of each joint |
| [`TactileState`](#tactilestate) | class | Raw values of the tactile sensors |
| [`Taxels`](#taxels) | class | A view that reads the values of one tactile area |
| [`CommandedState`](#commandedstate) | struct | The command of this cycle and the value sent to the actuators |

The enum values in this document do not change, and a new value takes the next number.

---

## enum `HandLifecycle`

```cpp
enum class HandLifecycle {
  Disconnected = 0,   // not connected to CAN
  Connected    = 1,   // receiving frames but sending nothing, so no torque
  Running      = 2,   // actuator enable confirmed, under control
  Faulted      = 3,   // stopped because the SDK caught an error
};

constexpr const char* to_string(HandLifecycle lifecycle) noexcept;
```

[`Hand::get_lifecycle()`](hand.md#handget_lifecycle) and [`Diagnostics::lifecycle`](types_diagnostics.md#diagnostics)
are observed values, not requested values. [`stop()`](hand.md#handstop) returns the hand to `Connected` after the
SDK confirms the quick stop. The hand leaves `Faulted` only through [`clear_fault()`](hand.md#handclear_fault) or
[`disconnect()`](hand.md#handdisconnect). The transitions and the calling rules are in
[6.2.2 State transition calls](../06_cpp_usage_guide.md#22-state-transition-calls).

---

## enum `HomingState`

```cpp
enum class HomingState {
  NotRun     = 0,  // not done yet. Right after connect(), and after clear_fault() from Faulted
  Succeeded  = 1,  // origin established. Commands other than Idle pass only in Succeeded
  InProgress = 2,  // in progress
  Failed     = 3,  // failed
};

constexpr const char* to_string(HomingState state) noexcept;
```

Read through `Diagnostics::homing_state`.

---

## enum `SetpointMode`

```cpp
enum class SetpointMode {
  None             = 0,  // no value. A cycle that did not apply the command
  ActuatorPosition = 1,  // actuator position
  ActuatorEffort   = 2,  // actuator effort
};

constexpr const char* to_string(SetpointMode mode) noexcept;
```

Read through the [`CommandedState::setpoint_mode`](#commandedstate) field.

---

## enum `CommandSource`

```cpp
enum class CommandSource {
  None     = 0,  // nothing sent. The lifecycle is Connected or Faulted
  Command  = 1,  // the received command
  Internal = 2,  // the SDK itself: quick stop, homing, the position hold after run(), the idle held before homing
};

constexpr const char* to_string(CommandSource source) noexcept;
```

Read through the [`CommandedState::source`](#commandedstate) field.

---

## `HandState`

| Field | Type | Description |
|---|---|---|
| `timestamp` | `std::int64_t` | The time of that cycle |
| `actuators` | [`ActuatorState`](#actuatorstate) | Position, velocity and current of each actuator |
| `joints` | [`JointState`](#jointstate) | Angle, velocity and estimated torque of each joint |
| `tactile` | [`TactileState`](#tactilestate) | Raw values of the tactile sensors |
| `commanded` | [`CommandedState`](#commandedstate) | The command of this cycle and the value sent to the actuators |

The `timestamp` field is in `CLOCK_REALTIME` epoch ns, and `0` means there is no value yet. It is for lining up
with rosbag or a ROS `header.stamp`. To measure the period, use the `loop_health.period_ms` field of
[`Diagnostics`](types_diagnostics.md#diagnostics).

### `HandState::HandState()`

```cpp
HandState() = default;
explicit HandState(const HandDescription& description);
```

The `HandState(description)` constructor makes the arrays at the lengths of the model that the `description`
argument describes. When you pass an object made this way to
[`Hand::get_state(HandState& out)`](hand.md#handget_state), the SDK copies only the values and does not allocate
memory, even when the kind of command changes. When you pass a default-constructed object or an object of another
model, the first `get_state(out)` call sets the lengths.

---

## `ActuatorState`

| Field | Type | Unit | Description |
|---|---|---|---|
| `position_count` | `std::vector<std::int32_t>` | encoder count | Actuator position |
| `velocity_rpm` | `std::vector<std::int32_t>` | rpm | Actuator velocity |
| `current_mA` | `std::vector<std::int16_t>` | mA | Actuator current |

The length of each array is the `actuator_count` field of [`HandDescription`](types_description.md#handdescription)
(16 for Gen2 and Gen2B), and the order follows the `actuator_names` field.

---

## `JointState`

| Field | Type | Unit | Description |
|---|---|---|---|
| `position_rad` | `std::vector<double>` | rad | Joint angles |
| `velocity_rad_s` | `std::vector<double>` | rad/s | Joint velocities, the passive joint4 included |
| `effort_Nm` | `std::vector<double>` | N·m | Estimated torque of the active joints. NaN on joint4 |

The length of each array is the `joint_count` field of [`HandDescription`](types_description.md#handdescription)
(21 for Gen2 and Gen2B), and the order follows the `joint_names` field.

The `effort_Nm` field is the joint torque estimated from the actuator current (`current_mA`) with the motor torque
constant. It leaves out transmission losses and friction, so it can differ from the actual joint torque. The
passive joint4 has no effort and reads NaN.

---

## `TactileState`

```cpp
class TactileState {
 public:
  TactileState() = default;
  explicit TactileState(const HandDescription& description);

  Taxels operator[](TactileArea area) const&;
  Taxels operator[](Finger finger) const&;
  Taxels operator[](TactileArea area) const&& = delete;
  Taxels operator[](Finger finger) const&& = delete;

  [[nodiscard]] std::size_t size() const noexcept;
  [[nodiscard]] const std::int32_t* begin() const& noexcept;
  [[nodiscard]] const std::int32_t* end() const& noexcept;
  const std::int32_t* begin() const&& = delete;
  const std::int32_t* end() const&& = delete;
};
```

The values are the raw values of the sensors, with no unit and no normalization. After you set a bias with
[`Hand::set_tactile_bias()`](hand.md#handset_tactile_bias), the values are the difference from the bias and can be
negative. [`Hand::get_tactile_bias()`](hand.md#handget_tactile_bias) returns the bias in this type too.

A `TactileState` holds as many values as the `taxel_count` field of
[`HandDescription`](types_description.md#handdescription) (143 for Gen2 and Gen2B), in the order of the
`tactile_areas` field. You read the values one tactile area at a time.

| What to read | Code | Result |
|---|---|---|
| One area | `state.tactile[ah2::TactileArea::Index]` | The [`Taxels`](#taxels) of that area |
| The area of one finger | `state.tactile[ah2::Finger::Index]` | The same `Taxels` as the `TactileArea` value of the same name picks |
| One value | `state.tactile[ah2::TactileArea::Index][7]` | A `std::int32_t` value |
| Every value | `for (std::int32_t value : state.tactile)` | Each taxel once, in the order of the `tactile_areas` field |
| The number of values | `state.tactile.size()` | The value of the `taxel_count` field |

- An area that the model does not have gives an empty `Taxels`. The `size()` function of an empty `Taxels` returns
  `0`, and a range-for loop over it runs 0 times.
- When you read at an index at or past the `size()` of the area, `Taxels` throws E110.
- The index in an area is the same as the number in the figure of [1.3 Tactile sensors](../01_specification.md#3-tactile-sensors).

The following example prints the name and the values of each area that the model has.

```cpp
const ah2::HandDescription& description = hand.get_description();
const ah2::HandState state = hand.get_state();

for (ah2::TactileArea area : description.tactile_areas) {
  std::printf("%s", ah2::to_string(area));
  for (std::int32_t value : state.tactile[area]) {
    std::printf(" %d", value);
  }
  std::printf("\n");
}
```

Code that picks an area from the `tactile` field of a temporary `HandState`, such as
`hand.get_state().tactile[ah2::TactileArea::Index][7]`, does not compile. The reason is that `Taxels` points at the
values instead of copying them, and C++ destroys the temporary `HandState` at the end of the statement. Keep the
`HandState` in a variable first, as in `const ah2::HandState state = hand.get_state();`, and read from it.

The tactile boards send their values each on their own, so the tactile areas in one `HandState` can be up to one
tactile period (10 ms) apart. The `timestamp` field is the one time of a `HandState`.

---

## `Taxels`

```cpp
class Taxels {
 public:
  std::int32_t operator[](std::size_t index) const;

  [[nodiscard]] std::size_t size() const noexcept;
  [[nodiscard]] const std::int32_t* begin() const noexcept;
  [[nodiscard]] const std::int32_t* end() const noexcept;
};
```

A read-only view that reads the values of one tactile area in a [`TactileState`](#tactilestate).
`state.tactile[area]` returns it, and user code cannot construct one directly.

| Member | Result |
|---|---|
| `operator[]` | The value of taxel `index` in the area. E110 when the `index` argument is at or past `size()` |
| `size()` | The number of taxels in the area. `0` for an area that the model does not have |
| `begin()`, `end()` | A range-for loop reads each taxel of the area once, in order |

`Taxels` points at the values of the `TactileState` instead of copying them. A `Taxels` that you got earlier becomes
unusable when the program destroys, assigns or moves that `TactileState`, or when a
[`Hand::get_state(HandState& out)`](hand.md#handget_state) call changes its lengths.

---

## `CommandedState`

| Field | Type | Description |
|---|---|---|
| `command_mode` | [`CommandMode`](types_command.md#enum-commandmode) | The kind of the last command received |
| `target` | `std::vector<double>` | The `target` of the last command received |
| `setpoint_mode` | [`SetpointMode`](#enum-setpointmode) | The kind of the `setpoint` value |
| `setpoint` | `std::vector<double>` | The value converted from the command and sent to the actuators (an actuator position or effort) |
| `source` | [`CommandSource`](#enum-commandsource) | What controlled the robot hand this cycle |

The length, unit and order of the `target` field follow the `command_mode` field: rad for the `active_joint_count`
active joints for a joint command, encoder count or 0.1% of rated current for the `actuator_count` actuators for an
actuator command, and empty for `Idle`. The `active_joint_count` and `actuator_count` fields are in
[`HandDescription`](types_description.md#handdescription). The `setpoint` field holds `actuator_count` values in
actuator order, and its unit follows the `setpoint_mode` field: encoder count for `ActuatorPosition` and 0.1% of
rated current for `ActuatorEffort`.

When the `source` value is not `Command`, the cycle did not apply the command. The `command_mode` field then keeps
the kind of the command, the `setpoint_mode` field is `None`, and the `target` and `setpoint` fields are all NaN.
