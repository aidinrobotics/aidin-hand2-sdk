[← C++ API Reference](../07_cpp_api_reference.md) | English | [한국어](../../ko/07_cpp_api_reference/types_config.md)

# `types/config.hpp`

| Symbol | Kind | Description |
|---|---|---|
| [`ConnectionMode`](#connectionmode-enum) | enum | The kinds of data that the SDK receives |
| [`SafetyPolicy`](#safetypolicy-enum) | enum | The safety policy that the SDK applies to actuator errors and lost tactile data |
| [`WorkspaceClamp`](#workspaceclamp-enum) | enum | How the SDK projects a joint command outside the workspace into the workspace |
| [`HandConfig`](#handconfig-struct) | struct | The settings that you pass to the [`create()`](hand_manager.md#handmanagercreate) function |
| [`JointPositionConfig`](#jointpositionconfig-struct) | struct | The low-pass filter and deadband settings of the joint position controller |
| [`JointImpedanceConfig`](#jointimpedanceconfig-struct) | struct | The stiffness and low-pass filter settings of the joint impedance controller |

The enum values in this document do not change, and a new value uses the next number.

---

## `ConnectionMode` enum

```cpp
enum class ConnectionMode {
  TactileIncluded = 0,
  TactileExcluded = 1,
  TactileOnly     = 2,
};

constexpr const char* to_string(ConnectionMode mode) noexcept;
```

The kinds of data that the SDK receives. The `to_string()` function returns the lowercase name (`"tactile_included"`,
`"tactile_excluded"`, `"tactile_only"`).

| Value | Data received | Behavior |
|---|---|---|
| `TactileIncluded` | 4 kinds of actuator data and 8 kinds of tactile data | The default |
| `TactileExcluded` | 4 kinds of actuator data | The SDK does not wait for or watch the tactile data |
| `TactileOnly` | 8 kinds of tactile data | The SDK receives only the tactile data, without controlling the actuators<br>Condition to connect: at least 1 kind of tactile data received<br>Lost tactile data: excluded from the conditions that change the lifecycle to `Faulted`<br>The [`run()`](hand.md#handrun) and [`home()`](hand.md#handhome) functions: E104 exception |

---

## `SafetyPolicy` enum

```cpp
enum class SafetyPolicy {
  LooseSafe  = 0,
  Safe       = 1,
  StrictSafe = 2,
};

constexpr const char* to_string(SafetyPolicy policy) noexcept;
```

The `actuator_safety_policy` and `tactile_safety_policy` fields of the [`HandConfig`](#handconfig-struct) struct use this enum. The `actuator_safety_policy` field defaults to `Safe` and the
`tactile_safety_policy` field to `LooseSafe`. The `to_string()` function returns the lowercase name (`"loose_safe"`, `"safe"`, `"strict_safe"`).

- The `actuator_safety_policy` field: when an actuator error exists, the SDK behaves as follows.

  | Situation | `LooseSafe` | `Safe` | `StrictSafe` |
  |---|---|---|---|
  | An actuator error exists when you call the [`run()`](hand.md#handrun) or [`home()`](hand.md#handhome) function | Proceeds | Exception | Exception |
  | The 3rd actuator error in the `Running` state | Stays `Running` | `Faulted` | `Faulted` |
  | An actuator error in the `Running` state is not cleared within 100 ms | Stays `Running` | `Faulted` | `Faulted` |

  The `Safe` value handles the `UnderVoltageError` error the same as the `LooseSafe` value, and changes the lifecycle to
  `Faulted` when the `UnderVoltageError` error is not cleared within 1 s.

- The `tactile_safety_policy` field: when the tactile data is lost, the SDK behaves as follows. The field applies only when the
  `connection_mode` field value is `TactileIncluded`.

  | Situation | `LooseSafe` | `Safe` | `StrictSafe` |
  |---|---|---|---|
  | The `connect()` function call | Connects at once | Waits until the 8 kinds of tactile data arrive | Waits until the 8 kinds of tactile data arrive |
  | The `receive_status` field of the tactile data is `Lost` when you call the `run()` or `home()` function | Proceeds | Exception | Exception |
  | The tactile data is lost in the `Running` state | Warning log | Warning log | `Faulted` |

> [!WARNING]
> When the `actuator_safety_policy` field value is `LooseSafe`, the robot hand does not stop even when actuator errors repeat. Use it
> only for development and hardware checks. The SDK writes a warning log when it connects.

---

## `WorkspaceClamp` enum

```cpp
enum class WorkspaceClamp {
  PreserveFlexion = 0,
  Nearest         = 1,
};

constexpr const char* to_string(WorkspaceClamp mode) noexcept;
```

The `mode` argument of the [`Hand::set_workspace_clamp()`](hand.md#handset_workspace_clamp) function and the
[`clamp()`](types_command.md#jointpositioncommandclamp) function uses this enum, and the default is `Nearest`. The `to_string()`
function returns the lowercase name (`"preserve_flexion"`, `"nearest"`).

For each finger, the commands of the flexion joint and the abduction joint share one workspace. When the commands of the two joints are outside the
workspace, the SDK projects them into the workspace as follows.

| Value | Projected point | Flexion command |
|---|---|---|
| `Nearest` | The nearest point on the boundary | Can change together with the abduction |
| `PreserveFlexion` | The point that keeps the flexion and reduces only the abduction to the boundary value | Kept when it is inside the flexion range |

The boundaries and the formulas are in [12. Joint limits](../12_workspace_limits.md).

---

## `HandConfig` struct

### `HandConfig::HandConfig()`

```cpp
HandConfig(std::string interface_name, HandSide hand_side, HandModel hand_model);
```

**Parameters**     ｜ `interface_name`: the CAN interface name · `hand_side`: `Left` or `Right` · `hand_model`: `Gen2` or `Gen2B`<br>
**Throws**         ｜ E101 (`interface_name` is an empty string) · E102 (`hand_side` is out of range) · E103 (`hand_model` is out of range)

### Member variables

| Field | Type | Default | Description |
|---|---|---|---|
| `interface_name` | `std::string` | required | The CAN interface name |
| `hand_side` | [`HandSide`](types_description.md#handside-enum) | required | The side of the robot hand |
| `hand_model` | [`HandModel`](types_description.md#handmodel-enum) | required | The robot hand model<br>What differs by model: the [`HandDescription`](types_description.md#handdescription-struct) struct, the kinematics, and the maximum stiffness of the joint impedance |
| `auto_home` | `bool` | `true` | Whether the [`run()`](hand.md#handrun) function homes automatically. Only when the `homing_state` field value is not `Succeeded` |
| `rt_cpu_affinity` | `int` | `-1` | The CPU number to pin the thread that runs the control and communication loop to<br>`-1`: no pinning, and the thread uses the CPU range of the thread that called the `connect()` function<br>Result of the application: the `affinity` row of the Connection Info log<br>Pinning failure: warning log |
| `disabled_actuators` | `std::vector<int>` | `{}` | The [actuator indexes](../01_specification.md#23-actuators) that you do not use |
| `connection_mode` | [`ConnectionMode`](#connectionmode-enum) | `TactileIncluded` | The connection mode of the robot hand |
| `actuator_safety_policy` | [`SafetyPolicy`](#safetypolicy-enum) | `Safe` | The safety policy that applies to actuator errors |
| `tactile_safety_policy` | [`SafetyPolicy`](#safetypolicy-enum) | `LooseSafe` | The safety policy that applies to lost tactile data |

An actuator that you specify in the `disabled_actuators` field gets no power, and the SDK also leaves it out of homing and error
monitoring. The `create()` function ignores an index outside the range, and the SDK writes a warning log.

---

## `JointPositionConfig` struct

You set a `JointPositionConfig` struct by passing it to the [`set_controller_config()`](hand.md#handset_controller_config) function.
Before you set it, the joint position controller works with the defaults in the following table.

| Field | Type | Default | Description |
|---|---|---|---|
| `filter_enabled` | `bool` | `true` | Whether to use the filter<br>`false`: skips both the low-pass filter and the deadband |
| `cutoff_freq` | `double` | `10.0` | The cutoff frequency of the low-pass filter [Hz]<br>Attenuates the frequency components above the cutoff frequency<br>`0`: skipped |
| `deadband` | `double` | `0.000873` | The minimum change of a command value to apply [rad]<br>Ignores a command value whose difference from the last applied value is smaller than the minimum change<br>`0`: skipped |

In the following case, the `set_controller_config()` function rejects the request and returns `false`.

- The `cutoff_freq` or `deadband` field value is NaN, Inf or negative

Read the values in use with the [`get_joint_position_config()`](hand.md#handget_joint_position_config) function.

---

## `JointImpedanceConfig` struct

You set a `JointImpedanceConfig` struct by passing it to the [`set_controller_config()`](hand.md#handset_controller_config) function.
Before you set it, the joint impedance controller works with the defaults in the table below.

### `JointImpedanceConfig::JointImpedanceConfig()`

```cpp
explicit JointImpedanceConfig(const HandDescription& description);
JointImpedanceConfig() = delete;
```

Sets the length of the `stiffness` field to the `active_joint_count` field value of the `description` argument and initializes every
value to `0.8`. The other fields are initialized to the defaults in the table below.

**Parameters**     ｜ `description`: the [`HandDescription`](types_description.md#handdescription-struct) of the robot hand that the settings apply to

### Member variables

| Field | Type | Default | Description |
|---|---|---|---|
| `stiffness` | `std::vector<double>` | All `0.8` | The stiffness of each active joint<br>Range: 0~1 (`1` is the maximum stiffness of the joint)<br>Length: [`active_joint_count`](types_description.md#handdescription-struct) |
| `filter_enabled` | `bool` | `true` | Whether to use the filter<br>`false`: skips the low-pass filter |
| `cutoff_freq` | `double` | `10.0` | The cutoff frequency of the low-pass filter [Hz]<br>Attenuates the frequency components above the cutoff frequency<br>`0`: skipped |

The order of the `stiffness` field is the same as the [`JointImpedanceCommand::target`](types_command.md#jointimpedancecommand-struct) field.

In the following cases, the `set_controller_config()` function rejects the request and returns `false`.

- The length of the `stiffness` field differs from the `active_joint_count` field value
- The `stiffness` field has a value that is NaN, Inf or outside 0~1
- The `cutoff_freq` field value is NaN, Inf or negative
