[← C++ API Reference](../07_cpp_api_reference.md) | English | [한국어](../../ko/07_cpp_api_reference/types_config.md)

# `types/config.hpp`

| Symbol | Kind | Description |
|---|---|---|
| [`ConnectionMode`](#enum-connectionmode) | enum | The CAN frames that the SDK uses |
| [`SafetyPolicy`](#enum-safetypolicy) | enum | The safety policy that the SDK applies to actuator errors and lost tactile frames |
| [`HandConfig`](#handconfig) | struct | The settings passed to [`create()`](hand_manager.md#handmanagercreate) |
| [`JointPositionConfig`](#jointpositionconfig) | struct | The filter settings of the joint position controller |
| [`JointImpedanceConfig`](#jointimpedanceconfig) | struct | The gain settings of the joint impedance controller |

---

## enum `ConnectionMode`

```cpp
enum class ConnectionMode {
  TactileIncluded = 0,
  TactileExcluded = 1,
  TactileOnly     = 2,
};

constexpr const char* to_string(ConnectionMode mode) noexcept;
```

Sets the CAN frames that the SDK uses. `to_string()` returns the lowercase name (`"tactile_included"`, `"tactile_excluded"`,
`"tactile_only"`).

| Value | Frames used | Behavior |
|---|---|---|
| `TactileIncluded` | 4 actuator frames and 8 tactile frames | The default |
| `TactileExcluded` | 4 actuator frames | The SDK neither waits for nor watches the tactile frames |
| `TactileOnly` | 8 tactile frames | The SDK does not control the actuators. One tactile frame is enough to connect, and lost frames do not make the hand `Faulted`. The SDK rejects [`run()`](hand.md#handrun) and [`home()`](hand.md#handhome) |

---

## enum `SafetyPolicy`

```cpp
enum class SafetyPolicy {
  LooseSafe  = 0,
  Safe       = 1,
  StrictSafe = 2,
};

constexpr const char* to_string(SafetyPolicy policy) noexcept;
```

The `actuator_safety_policy` and `tactile_safety_policy` fields of [`HandConfig`](#handconfig) use this enum, and both
default to `Safe`. `to_string()` returns the lowercase name (`"loose_safe"`, `"safe"`, `"strict_safe"`).

- `actuator_safety_policy` field: decides whether the SDK stops the robot hand on an actuator error.

  | Situation | `LooseSafe` | `Safe` | `StrictSafe` |
  |---|---|---|---|
  | Actuator error present at a [`run()`](hand.md#handrun) or [`home()`](hand.md#handhome) call | Continues | Rejects | Rejects |
  | 3rd actuator error while `Running` | Keeps running | `Faulted` | `Faulted` |
  | Actuator error not cleared within 100 ms while `Running` | Keeps running | `Faulted` | `Faulted` |

  `Safe` handles `UnderVoltageError` the same as `LooseSafe`, except that the hand becomes `Faulted` when the
  error does not clear within 1000 ms.

- `tactile_safety_policy` field: decides whether the SDK stops the robot hand when tactile frames are lost. The
  SDK uses it only when `connection_mode` is `TactileIncluded`.

  | Situation | `LooseSafe` | `Safe` | `StrictSafe` |
  |---|---|---|---|
  | `connect()` call | Connects at once | Waits for all 8 tactile frames | Waits for all 8 tactile frames |
  | Tactile frames lost at a `run()` or `home()` call | Continues | Rejects | Rejects |
  | Tactile frames lost while `Running` | Warning log | Warning log | `Faulted` |

`LooseSafe` does not stop the robot hand on actuator errors, so use it only for development and hardware checks.
When `actuator_safety_policy` is `LooseSafe`, the SDK leaves a warning log at connection.

---

## `HandConfig`

### `HandConfig::HandConfig()`

```cpp
HandConfig(std::string interface_name, HandSide hand_side, HandModel hand_model);
```

**Parameters**     ｜ `interface_name`: CAN interface name · `hand_side`: `Left` or `Right` · `hand_model`: `Gen2` or `Gen2B`<br>
**Throws**         ｜ E101 · E102 · E103: when the `interface_name` field is empty, or the `hand_side` or `hand_model` field is out of range

---

### Member variables

| Field | Type | Default | Description |
|---|---|---|---|
| `interface_name` | `std::string` | required | CAN interface name |
| `hand_side` | [`HandSide`](types_description.md#enum-handside) | required | Which side the robot hand is |
| `hand_model` | [`HandModel`](types_description.md#enum-handmodel) | required | The robot hand's model. The [`HandDescription`](types_description.md#handdescription), the kinematics and the hard stiffness of the joint impedance follow it |
| `auto_home` | `bool` | `true` | Whether [`run()`](hand.md#handrun) homes automatically. Only when the `homing_state` value is not `Succeeded` |
| `rt_cpu_affinity` | `int` | `-1` | The CPU to pin the thread that runs the control and communication loop to. `-1` pins nothing, and the thread keeps the CPUs of the thread that calls `connect()`. The `affinity` row of the Connection Info log shows the CPUs the thread got, and the SDK logs a warning when the pinning fails |
| `disabled_actuators` | `std::vector<int>` | `{}` | Actuator indices not in use |
| `connection_mode` | [`ConnectionMode`](#enum-connectionmode) | `TactileIncluded` | The CAN frames that the SDK uses |
| `actuator_safety_policy` | [`SafetyPolicy`](#enum-safetypolicy) | `Safe` | The safety policy that the SDK applies to actuator errors |
| `tactile_safety_policy` | [`SafetyPolicy`](#enum-safetypolicy) | `Safe` | The safety policy that the SDK applies to lost tactile frames |

An actuator listed in the `disabled_actuators` field gets no power, and the SDK also leaves it out of homing and
error monitoring. `create()` ignores an out-of-range index and writes a warning log.

---

## `JointPositionConfig`

Separate from [`HandConfig`](#handconfig) and set only through
[`set_controller_config()`](hand.md#handset_controller_config). Until you set it, the SDK uses the defaults below.

| Field | Type | Default | Description |
|---|---|---|---|
| `filter_enabled` | `bool` | `true` | Whether the deadband and the low-pass are used. `false` skips both |
| `cutoff_freq` | `double` | `10.0` | Per-section corner of the 3rd-order low-pass [Hz]. `0` turns it off |
| `deadband` | `double` | `0.000873` | Target change small enough to ignore [rad]. `0` turns it off |

If either the `cutoff_freq` or the `deadband` value is non-finite or negative, `set_controller_config()` rejects the call
and returns `false`. Read the current values with [`get_joint_position_config()`](hand.md#handget_joint_position_config).

---

## `JointImpedanceConfig`

Set only through [`set_controller_config()`](hand.md#handset_controller_config). Until you set it, the SDK uses the
defaults below.

| Field | Type | Default | Description |
|---|---|---|---|
| `stiffness` | `std::vector<double>` | all `0.8` | Stiffness per active joint, [`active_joint_count`](types_description.md#handdescription) values. 0 to 1, 1 = the joint's hard stiffness |
| `filter_enabled` | `bool` | `true` | Whether the target low-pass filter is used |
| `cutoff_freq` | `double` | `10.0` | Cutoff frequency of the target low-pass filter [Hz] |

The `stiffness` field follows the order of
[`JointImpedanceCommand::target`](types_command.md#jointimpedancecommand). If the length of the `stiffness` field
differs from `active_joint_count`, a value in it is non-finite or outside 0 to 1, or the `cutoff_freq` field is
non-finite or negative, `set_controller_config()` rejects the call and returns `false`.

---

### `JointImpedanceConfig::JointImpedanceConfig()`

```cpp
explicit JointImpedanceConfig(const HandDescription& description);
JointImpedanceConfig() = delete;
```

Makes the settings with `0.8` in the `stiffness` field, as many values as the `active_joint_count` of `description`.
The other fields hold the defaults in the table above.

**Parameters**     ｜ `description`: the [`HandDescription`](types_description.md#handdescription) of the robot hand that receives the settings
