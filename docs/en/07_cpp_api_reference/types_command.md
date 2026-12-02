[← C++ API Reference](../07_cpp_api_reference.md) | English | [한국어](../../ko/07_cpp_api_reference/types_command.md)

# `types/command.hpp`

| Symbol | Kind | Description |
|---|---|---|
| [`CommandMode`](#enum-commandmode) | enum | The active controller |
| [`Idle`](#idle) | struct | Torque-free |
| [`JointPositionCommand`](#jointpositioncommand) | struct | Joint position target |
| [`JointImpedanceCommand`](#jointimpedancecommand) | struct | Joint impedance target |
| [`ActuatorPositionCommand`](#actuatorpositioncommand) | struct | Actuator position target |
| [`ActuatorEffortCommand`](#actuatoreffortcommand) | struct | Actuator effort target |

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

One to one with the [`set_command()`](hand.md#handset_command) argument types.
[`get_command_mode()`](hand.md#handget_command_mode) returns it, and the
[`CommandedState::controller_input_mode`](types_state.md#commandedstate) field holds it. Each value
stays fixed, and a new mode takes the next number.

## `Idle`

```cpp
struct Idle {};
```

No members. It sends an effort of `0` to every actuator. The actuators stay enabled, so moving a joint by
hand meets slight resistance. To remove the torque completely, use [`stop()`](hand.md#handstop).

## `JointPositionCommand`

| Field | Type | Unit | Description |
|---|---|---|---|
| `target` | `std::array<double, kActiveJointCount>` | rad | 16 active joint position targets |

### `JointPositionCommand::clamp()`

```cpp
void clamp();
```

Projects `target` into the reachable range of each finger.

**Notes**          ｜ [`set_command()`](hand.md#handset_command) applies the same projection to a joint
command, so call this yourself only to inspect the result before sending. The range model is in
[Joint limits](../12_workspace_limits.md).

## `JointImpedanceCommand`

| Field | Type | Unit | Description |
|---|---|---|---|
| `target` | `std::array<double, kActiveJointCount>` | rad | 16 active joint position targets |

The gains are not in the command; they live in
[`ControllerConfig::JointImpedanceController`](types_config.md#controllerconfigjointimpedancecontroller).

### `JointImpedanceCommand::clamp()`

```cpp
void clamp();
```

Same as [`JointPositionCommand::clamp()`](#jointpositioncommandclamp).

## `ActuatorPositionCommand`

| Field | Type | Unit | Description |
|---|---|---|---|
| `target` | `std::array<double, kActuatorCount>` | encoder count | 16 actuator position targets |

## `ActuatorEffortCommand`

| Field | Type | Unit | Description |
|---|---|---|---|
| `target` | `std::array<double, kActuatorCount>` | 0.1% of rated current (`1000` = 100%) | 16 effort targets |

The sign is direction, and the magnitude only goes out as far as `max_effort`.

## Validation

Any of these drops the whole command and leaves the previous one in effect.

| Condition | Result |
|---|---|
| NaN or Inf in `target` | No exception. Warning log, `Diagnostics::nan_command_count` increments |
| `ActuatorPositionCommand::target` outside the `int32` range | No exception. Warning log, `Diagnostics::nan_command_count` increments |
| `homing_state != Succeeded` ([`Idle`](#idle) exempt) | `WrongCallOrder` |

---
