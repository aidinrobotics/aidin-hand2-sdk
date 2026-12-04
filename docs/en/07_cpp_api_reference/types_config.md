[← C++ API Reference](../07_cpp_api_reference.md) | English | [한국어](../../ko/07_cpp_api_reference/types_config.md)

# `types/config.hpp`

| Symbol | Kind | Description |
|---|---|---|
| [`ConnectionMode`](#enum-connectionmode) | enum | The CAN frames that the SDK uses |
| [`SafetyPolicy`](#enum-safetypolicy) | enum | How strictly the SDK handles actuator errors and lost tactile frames |
| [`HandConfig`](#handconfig) | struct | The settings passed to [`create()`](hand_manager.md#handmanagercreate) |
| [`JointPositionConfig`](#jointpositionconfig) | struct | The filter settings of the joint position controller |
| [`JointImpedanceConfig`](#jointimpedanceconfig) | struct | The gain settings of the joint impedance controller |

---

## enum `ConnectionMode`

```cpp
enum class ConnectionMode {
  HandAndTactile = 0,
  HandOnly       = 1,
  TactileOnly    = 2,
};

constexpr const char* to_string(ConnectionMode mode) noexcept;
```

Sets the CAN frames that the SDK uses. When [`connect()`](hand.md#handconnect) succeeds, when the SDK considers the
communication lost, and what `alert` looks at all follow this value. `to_string()` returns the lowercase name used
in launch arguments and settings files (`"hand_and_tactile"`, `"hand_only"`, `"tactile_only"`).

| Value | Frames used | Behavior |
|---|---|---|
| `HandAndTactile` | 4 actuator frames and 8 tactile frames | The default. `tactile_safety_policy` decides how the SDK handles the tactile frames |
| `HandOnly` | 4 actuator frames | The SDK neither waits for nor watches the tactile frames. For a robot hand without tactile sensors or with them turned off |
| `TactileOnly` | 8 tactile frames | The SDK does not control the actuators. One tactile frame is enough to connect, and lost frames do not make the hand `Faulted`. The SDK rejects [`run()`](hand.md#handrun) and [`home()`](hand.md#handhome) with E104 |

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

The `hand_safety_policy` and `tactile_safety_policy` fields of [`HandConfig`](#handconfig) use this enum, and both
default to `Safe`. `to_string()` returns the lowercase name (`"loose_safe"`, `"safe"`, `"strict_safe"`).

The `hand_safety_policy` field handles actuator errors.

| Actuator error | `LooseSafe` | `Safe` | `StrictSafe` |
|---|---|---|---|
| Present when [`run()`](hand.md#handrun) or [`home()`](hand.md#handhome) starts | Clears and continues | Rejects (E502) | Rejects (E502) |
| 3rd while running | Keeps running | `Faulted` (E507) | `Faulted` (E507) |
| Not cleared within 100 ms while running | Keeps running | `Faulted` (E506) | `Faulted` (E506) |
| Remains after [`clear_fault()`](hand.md#handclear_fault) | Succeeds | Fails (E506) | Fails (E506) |

- `Safe` handles only `UnderVoltageError` differently. It clears the error at start and continues, does not count
  it, waits up to 1000 ms, and succeeds even if the error remains after `clear_fault()`.
- An enable lost without an error (`EnableLost`) also counts as an error. The count starts from 0 each time the
  hand enters `Running`.

The `tactile_safety_policy` field handles lost tactile frames, and the SDK uses it only when `connection_mode` is
`HandAndTactile`.

| Tactile frames | `LooseSafe` | `Safe` | `StrictSafe` |
|---|---|---|---|
| `connect()` | Does not wait | Waits for all 8 | Waits for all 8 |
| Lost when `run()` or `home()` starts | Continues | Rejects (E403) | Rejects (E403) |
| Lost while running | Warning log | Warning log | `Faulted` (E403) |

`LooseSafe` does not stop the robot hand on actuator errors, so use it only for development and hardware checks.
When `hand_safety_policy` is `LooseSafe`, the SDK leaves a warning log at connection.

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
| `rt_cpu_affinity` | `int` | `-1` | The CPU to pin the thread that runs the control and communication loop to. `-1` for no pinning. The result of the pinning appears in the Connection Info log at connection |
| `disabled_actuators` | `std::vector<int>` | `{}` | Actuator indices not in use |
| `connection_mode` | [`ConnectionMode`](#enum-connectionmode) | `HandAndTactile` | The CAN frames that the SDK uses |
| `hand_safety_policy` | [`SafetyPolicy`](#enum-safetypolicy) | `Safe` | How strictly the SDK handles actuator errors |
| `tactile_safety_policy` | [`SafetyPolicy`](#enum-safetypolicy) | `Safe` | How strictly the SDK handles lost tactile frames |

An actuator listed in the `disabled_actuators` field stays in shutdown with no power applied, and the SDK also
leaves it out of homing and error monitoring. Homing fails while an actuator does not respond, so list such an
actuator in this field. The details are in [6.1.2 HandConfig](../06_cpp_usage_guide.md#12-handconfig).

> [!NOTE]
> The ROS 2 bringup uses its own defaults. They can differ from the SDK defaults above, so read the ROS 2 launch
> documentation alongside this.

---

## `JointPositionConfig`

Separate from [`HandConfig`](#handconfig) and set only through
[`set_controller_config()`](hand.md#handset_controller_config). Until you set it, the SDK uses the defaults below.

| Field | Type | Default | Description |
|---|---|---|---|
| `filter_enabled` | `bool` | `true` | Whether the deadband and the low-pass are used. `false` skips both |
| `cutoff_freq` | `double` | `10.0` | Per-section corner of the 3rd-order low-pass [Hz]. `0` turns it off |
| `deadband` | `double` | `0.000873` | Target change small enough to ignore [rad]. `0` turns it off |

How to choose the two values is in
[6.4.2.1 Joint position controller](../06_cpp_usage_guide.md#421-joint-position-controller). If either is
non-finite or negative, [`set_controller_config()`](hand.md#handset_controller_config) throws E106. Read the
current values with [`get_joint_position_config()`](hand.md#handget_joint_position_config).

---

## `JointImpedanceConfig`

Set only through [`set_controller_config()`](hand.md#handset_controller_config). Until you set it, the SDK uses the
defaults below. The usual path is to read the current values with
[`get_joint_impedance_config()`](hand.md#handget_joint_impedance_config), change the fields, and pass the result.

| Field | Type | Default | Description |
|---|---|---|---|
| `stiffness` | `std::vector<double>` | all `0.8` | Stiffness per active joint, [`active_joint_count`](types_description.md#handdescription) values. 0 to 1, 1 = the joint's hard stiffness |
| `filter_enabled` | `bool` | `true` | Whether the target low-pass filter is used |
| `cutoff_freq` | `double` | `10.0` | Cutoff frequency of the target low-pass filter [Hz] |

The `stiffness` field follows the order of
[`JointImpedanceCommand::target`](types_command.md#jointimpedancecommand). `set_controller_config()` throws E109
when the length of the `stiffness` field differs from the `active_joint_count` value, E107 when the `stiffness`
field holds a value that is non-finite or outside 0 to 1, and E108 when the `cutoff_freq` field is non-finite or
negative, and keeps the previous settings. On Gen2, an empty `stiffness` field gives this E109 exception message.

```text
[E109] cannot set controller config: stiffness has 0 values, expected 16
```

---

### `JointImpedanceConfig::JointImpedanceConfig()`

```cpp
explicit JointImpedanceConfig(const HandDescription& description);
JointImpedanceConfig() = delete;
```

Makes the settings with the defaults of the `description` model. The `stiffness` field holds
`active_joint_count` values of `0.8`, and the other fields hold the defaults in the table above.

**Parameters**     ｜ `description`: the [`HandDescription`](types_description.md#handdescription) of the robot hand that receives the settings<br>
**Notes**          ｜ There is no default constructor, so start from the current values with
`JointImpedanceConfig config = hand.get_joint_impedance_config();` or from the defaults with
`JointImpedanceConfig config(hand.get_description());`
