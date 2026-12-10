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
[`CommandedState::command_mode`](types_state.md#commandedstate) field holds it. The numbers do not change.

---

## `Idle`

```cpp
struct Idle {};
```

Sends an effort of `0` to every actuator. The actuators stay enabled and the hand stays `Running`. To end the
control, call [`Hand::stop()`](hand.md#handstop).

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

**Parameters**     ｜ `description`: the [`HandDescription`](types_description.md#handdescription) of the robot hand that receives the command

---

### `JointPositionCommand::clamp()`

```cpp
void clamp(const HandDescription& description);
```

Projects the `target` field into the joint limits of each finger.

**Parameters**     ｜ `description`: the `HandDescription` of the robot hand that receives the command<br>
**Throws**         ｜ E109 (the length of `target` differs from `active_joint_count`). The `target` field then stays unchanged<br>
**Notes**          ｜ [`set_command()`](hand.md#handset_command) applies the same projection. The range model is in
[Joint limits](../12_workspace_limits.md)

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

**Parameters**     ｜ `description`: the [`HandDescription`](types_description.md#handdescription) of the robot hand that receives the command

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

The SDK sends a value below `1000` as `1000`.

---

### `ActuatorPositionCommand::ActuatorPositionCommand()`

```cpp
explicit ActuatorPositionCommand(const HandDescription& description);
ActuatorPositionCommand() = delete;
```

Makes a command whose `target` field holds as many `0` values as the `actuator_count` value of `description`.

**Parameters**     ｜ `description`: the [`HandDescription`](types_description.md#handdescription) of the robot hand that receives the command

---

## `ActuatorEffortCommand`

| Field | Type | Unit | Description |
|---|---|---|---|
| `target` | `std::vector<double>` | 0.1% of rated current | One effort target per actuator, [`actuator_count`](types_description.md#handdescription) values |

The sign gives the direction, and the magnitude goes out only up to the `max_effort` value. The rated current is
the `rated_current_mA` field of [`HandDescription`](types_description.md#handdescription), 400 mA on Gen2 and
Gen2B.

---

### `ActuatorEffortCommand::ActuatorEffortCommand()`

```cpp
explicit ActuatorEffortCommand(const HandDescription& description);
ActuatorEffortCommand() = delete;
```

Makes a command whose `target` field holds as many `0` values as the `actuator_count` value of `description`.

**Parameters**     ｜ `description`: the [`HandDescription`](types_description.md#handdescription) of the robot hand that receives the command

---

## Validation

If the `target` field holds any of the values in the table below, [`set_command()`](hand.md#handset_command) rejects
the whole command, returns `false` and keeps the previous command. Each rejection increments the
`rejected_command_count` field of [`Diagnostics`](types_diagnostics.md#diagnostics) by 1.

| Command | Rejected values |
|---|---|
| Every command | NaN or Inf |
| `ActuatorPositionCommand` | Outside the `int32` range |
