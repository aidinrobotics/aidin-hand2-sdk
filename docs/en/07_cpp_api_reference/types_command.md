[← C++ API Reference](../07_cpp_api_reference.md) | English | [한국어](../../ko/07_cpp_api_reference/types_command.md)

# `types/command.hpp`

| Symbol | Kind | Description |
|---|---|---|
| [`CommandMode`](#enum-commandmode) | enum | The active controller |
| [`Idle`](#idle) | struct | Set the effort of every actuator to `0` |
| [`JointPositionCommand`](#jointpositioncommand) | struct | Joint position target |
| [`JointImpedanceCommand`](#jointimpedancecommand) | struct | Joint impedance target |
| [`ActuatorPositionCommand`](#actuatorpositioncommand) | struct | Actuator position target |
| [`ActuatorEffortCommand`](#actuatoreffortcommand) | struct | Actuator effort target |

---

## enum `CommandMode`

```cpp
enum class CommandMode {
  Idle             = 0,
  JointPosition    = 1,
  JointImpedance   = 2,
  ActuatorPosition = 3,
  ActuatorEffort   = 4,
};

constexpr const char* to_string(CommandMode mode) noexcept;
```

One to one with the argument types of [`set_command()`](hand.md#handset_command).
[`get_command_mode()`](hand.md#handget_command_mode) returns it, and the
[`CommandedState::command_mode`](types_state.md#commandedstate) field holds it. Each value stays fixed, and a new
mode takes the next number.

---

## `Idle`

```cpp
struct Idle {};
```

No members. It sends an effort of `0` to every actuator. The actuators stay enabled, so moving a joint by hand
meets slight resistance. To release the force completely, use [`stop()`](hand.md#handstop).

---

## `JointPositionCommand`

| Field | Type | Unit | Description |
|---|---|---|---|
| `target` | `std::vector<double>` | rad | One position target per active joint, [`active_joint_count`](types_description.md#handdescription) values |

---

### `JointPositionCommand::JointPositionCommand()`

```cpp
explicit JointPositionCommand(const HandDescription& description);
JointPositionCommand() = delete;
```

Makes a command whose `target` field holds as many `0` values as the `active_joint_count` value of `description`.

**Parameters**     ｜ `description`: the [`HandDescription`](types_description.md#handdescription) of the robot hand that receives the command<br>
**Notes**          ｜ There is no default constructor, so make the command as `JointPositionCommand command(hand.get_description());`

---

### `JointPositionCommand::clamp()`

```cpp
void clamp(const HandDescription& description);
```

Projects the `target` field into the joint limits of each finger. When the length of the `target` field differs
from the `active_joint_count` value of `description`, the function throws E109 and leaves the `target` field
unchanged. On Gen2, a `target` field with 21 values gives this exception message.

```text
[E109] cannot clamp command: target has 21 values, expected 16
```

**Parameters**     ｜ `description`: the `HandDescription` of the robot hand that receives the command<br>
**Throws**         ｜ E109<br>
**Notes**          ｜ [`set_command()`](hand.md#handset_command) applies the same projection, so call this yourself
only to check the result before sending. The range model is in [Joint limits](../12_workspace_limits.md)

---

## `JointImpedanceCommand`

| Field | Type | Unit | Description |
|---|---|---|---|
| `target` | `std::vector<double>` | rad | One position target per active joint, [`active_joint_count`](types_description.md#handdescription) values |

The gains are not in the command. They are in [`JointImpedanceConfig`](types_config.md#jointimpedanceconfig), and
you set them with [`set_controller_config()`](hand.md#handset_controller_config).

---

### `JointImpedanceCommand::JointImpedanceCommand()`

```cpp
explicit JointImpedanceCommand(const HandDescription& description);
JointImpedanceCommand() = delete;
```

Makes a command whose `target` field holds as many `0` values as the `active_joint_count` value of `description`.

**Parameters**     ｜ `description`: the [`HandDescription`](types_description.md#handdescription) of the robot hand that receives the command<br>
**Notes**          ｜ There is no default constructor, so make the command as `JointImpedanceCommand command(hand.get_description());`

---

### `JointImpedanceCommand::clamp()`

```cpp
void clamp(const HandDescription& description);
```

Same as [`JointPositionCommand::clamp()`](#jointpositioncommandclamp).

---

## `ActuatorPositionCommand`

| Field | Type | Unit | Description |
|---|---|---|---|
| `target` | `std::vector<double>` | encoder count | One position target per actuator, [`actuator_count`](types_description.md#handdescription) values |

The SDK raises a value below `1000` to `1000` before sending it.

---

### `ActuatorPositionCommand::ActuatorPositionCommand()`

```cpp
explicit ActuatorPositionCommand(const HandDescription& description);
ActuatorPositionCommand() = delete;
```

Makes a command whose `target` field holds as many `0` values as the `actuator_count` value of `description`.

**Parameters**     ｜ `description`: the [`HandDescription`](types_description.md#handdescription) of the robot hand that receives the command<br>
**Notes**          ｜ There is no default constructor, so make the command as `ActuatorPositionCommand command(hand.get_description());`

---

## `ActuatorEffortCommand`

| Field | Type | Unit | Description |
|---|---|---|---|
| `target` | `std::vector<double>` | 0.1% of rated current | One effort target per actuator, [`actuator_count`](types_description.md#handdescription) values |

The sign gives the direction, and the magnitude goes out only up to the `max_effort` value. The rated current is
the `rated_current_A` field of [`HandDescription`](types_description.md#handdescription), 0.4 A on Gen2 and
Gen2B, so `1000` (100%) corresponds to 400 mA.

---

### `ActuatorEffortCommand::ActuatorEffortCommand()`

```cpp
explicit ActuatorEffortCommand(const HandDescription& description);
ActuatorEffortCommand() = delete;
```

Makes a command whose `target` field holds as many `0` values as the `actuator_count` value of `description`.

**Parameters**     ｜ `description`: the [`HandDescription`](types_description.md#handdescription) of the robot hand that receives the command<br>
**Notes**          ｜ There is no default constructor, so make the command as `ActuatorEffortCommand command(hand.get_description());`

---

## Validation

[`set_command()`](hand.md#handset_command) checks the length of the `target` field first. When the length differs
from the `active_joint_count` value for a joint command or the `actuator_count` value for an actuator command,
`set_command()` throws E109 and keeps the previous command. This check comes before the lifecycle check, so
`set_command()` throws E109 in every lifecycle state, and the `rejected_command_count` field of
[`Diagnostics`](types_diagnostics.md#diagnostics) does not grow. On Gen2, a joint command whose `target` field has
21 values gives this exception message.

```text
[E109] cannot set command: target has 21 values, expected 16
```

If the length is right but the `target` field holds any of the values below, `set_command()` rejects the whole
command without an exception and keeps the previous command.

| Command | Rejected values |
|---|---|
| Every command | NaN or Inf |
| `ActuatorPositionCommand` | Outside the `int32` range |

Each rejection increments the `rejected_command_count` field of `Diagnostics` by 1, and the SDK leaves one warning
log when the rejections start. If a command is rejected again after a valid command, the SDK leaves the warning log
again.
