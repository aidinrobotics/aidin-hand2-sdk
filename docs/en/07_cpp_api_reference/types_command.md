[← C++ API Reference](../07_cpp_api_reference.md) | English | [한국어](../../ko/07_cpp_api_reference/types_command.md)

# `types/command.hpp`

| Symbol | Kind | Description |
|---|---|---|
| [`CommandMode`](#commandmode-enum) | enum | The kind of command struct |
| [`Idle`](#idle-struct) | struct | A command that sends effort `0` to every actuator |
| [`JointPositionCommand`](#jointpositioncommand-struct) | struct | A joint angle command that the joint position controller processes |
| [`JointImpedanceCommand`](#jointimpedancecommand-struct) | struct | A joint angle command that the joint impedance controller processes |
| [`ActuatorPositionCommand`](#actuatorpositioncommand-struct) | struct | An actuator position command |
| [`ActuatorEffortCommand`](#actuatoreffortcommand-struct) | struct | An actuator effort command |

The enum values in this document do not change, and a new value uses the next number.

---

## `CommandMode` enum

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

The kind of command struct that you pass to the [`set_command()`](hand.md#handset_command) function. One value
corresponds to one command struct (`JointPosition`: the `JointPositionCommand` struct). The
[`get_command_mode()`](hand.md#handget_command_mode) function returns it, and the
[`CommandedState::command_mode`](types_state.md#commandedstate-struct) field stores it.

---

## `Idle` struct

```cpp
struct Idle {};
```

The `Idle` command keeps the actuators enabled and the `Running` state, and sends effort `0` to every actuator. To end
the control, call the [`Hand::stop()`](hand.md#handstop) function.

---

## `JointPositionCommand` struct

### `JointPositionCommand::JointPositionCommand()`

```cpp
explicit JointPositionCommand(const HandDescription& description);
JointPositionCommand() = delete;
```

Sets the length of the `target` field to the `active_joint_count` field value of the `description` argument and
initializes every value to `0`.

**Parameters**     ｜ `description`: the [`HandDescription`](types_description.md#handdescription-struct) of the robot hand that the command controls

### Member variables

| Field | Type | Unit | Description |
|---|---|---|---|
| `target` | `std::vector<double>` | rad | The joint angle of each active joint<br>Length: [`active_joint_count`](types_description.md#handdescription-struct) |

### `JointPositionCommand::clamp()`

```cpp
void clamp(const HandDescription& description, WorkspaceClamp mode = WorkspaceClamp::Nearest);
```

Projects the `target` field into the workspace of each finger.

**Parameters**     ｜ `description`: the `HandDescription` struct of the robot hand that the command controls · `mode`: how to project a value outside the range ([`WorkspaceClamp`](types_config.md#workspaceclamp-enum))<br>
**Throws**         ｜ E109 (the length of `target` differs from the `active_joint_count` field value). When it throws, the function does not write values into the `target` field<br>
**Notes**          ｜ When you pass the return value of the [`get_workspace_clamp()`](hand.md#handget_workspace_clamp) function as the
`mode` argument, the result equals the projection that the [`set_command()`](hand.md#handset_command) function applies. The range model is in
[12. Joint limits](../12_workspace_limits.md)

---

## `JointImpedanceCommand` struct

### `JointImpedanceCommand::JointImpedanceCommand()`

```cpp
explicit JointImpedanceCommand(const HandDescription& description);
JointImpedanceCommand() = delete;
```

Sets the length of the `target` field to the `active_joint_count` field value of the `description` argument and
initializes every value to `0`.

**Parameters**     ｜ `description`: the [`HandDescription`](types_description.md#handdescription-struct) of the robot hand that the command controls

### Member variables

| Field | Type | Unit | Description |
|---|---|---|---|
| `target` | `std::vector<double>` | rad | The joint angle of each active joint<br>Length: [`active_joint_count`](types_description.md#handdescription-struct) |

The magnitude of the effort that the SDK sends to the actuators is limited to the max effort that you set with the
[`set_max_effort()`](hand.md#handset_max_effort) function.

You set the stiffness and the low-pass filter by passing a [`JointImpedanceConfig`](types_config.md#jointimpedanceconfig-struct)
struct to the [`set_controller_config()`](hand.md#handset_controller_config) function.

### `JointImpedanceCommand::clamp()`

```cpp
void clamp(const HandDescription& description, WorkspaceClamp mode = WorkspaceClamp::Nearest);
```

The same as the [`JointPositionCommand::clamp()`](#jointpositioncommandclamp) function.

---

## `ActuatorPositionCommand` struct

### `ActuatorPositionCommand::ActuatorPositionCommand()`

```cpp
explicit ActuatorPositionCommand(const HandDescription& description);
ActuatorPositionCommand() = delete;
```

Sets the length of the `target` field to the `actuator_count` field value of the `description` argument and
initializes every value to `0`.

**Parameters**     ｜ `description`: the [`HandDescription`](types_description.md#handdescription-struct) of the robot hand that the command controls

### Member variables

| Field | Type | Unit | Description |
|---|---|---|---|
| `target` | `std::vector<double>` | encoder count | The position of each actuator<br>Length: [`actuator_count`](types_description.md#handdescription-struct) |

The SDK sends a value of the `target` field that is smaller than `1000` as `1000`.

---

## `ActuatorEffortCommand` struct

### `ActuatorEffortCommand::ActuatorEffortCommand()`

```cpp
explicit ActuatorEffortCommand(const HandDescription& description);
ActuatorEffortCommand() = delete;
```

Sets the length of the `target` field to the `actuator_count` field value of the `description` argument and
initializes every value to `0`.

**Parameters**     ｜ `description`: the [`HandDescription`](types_description.md#handdescription-struct) of the robot hand that the command controls

### Member variables

| Field | Type | Unit | Description |
|---|---|---|---|
| `target` | `std::vector<double>` | 0.1% of rated current | The effort of each actuator<br>Length: [`actuator_count`](types_description.md#handdescription-struct) |

The sign of a `target` field value is the direction of the effort. The magnitude of the effort that the SDK sends to the actuators
is limited to the max effort that you set with the [`set_max_effort()`](hand.md#handset_max_effort) function, and the rated current
is 400 mA.

---

## Validation

When the `target` field has a value from the following table, the [`set_command()`](hand.md#handset_command) function
rejects the command and returns `false`. The SDK keeps sending the previous command, and the `rejected_command_count` field of the
[`Diagnostics`](types_diagnostics.md#diagnostics-struct) struct increases by 1.

| Command struct | Rejected values |
|---|---|
| Every command | NaN or Inf |
| `ActuatorPositionCommand` | Outside the `int32` range |
