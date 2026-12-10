[← C++ API Reference](../07_cpp_api_reference.md) | English | [한국어](../../ko/07_cpp_api_reference/types_description.md)

# `types/description.hpp`

| Symbol | Kind | Description |
|---|---|---|
| [`HandSide`](#enum-handside) | enum | Left / right |
| [`Finger`](#enum-finger) | enum | The kind of finger |
| [`TactileArea`](#enum-tactilearea) | enum | The kind of tactile area |
| [`HandModel`](#enum-handmodel) | enum | The robot hand's model |
| [`to_string()`](#to_string) | function | `HandModel` → string |
| [`parse_hand_model()`](#parse_hand_model) | function | string → `HandModel` |
| [`HandDescription`](#handdescription) | struct | The array lengths, orders and names of a model |
| [`get_description()`](#get_description) | function | `HandModel` → `HandDescription` |
| [`HandInfo`](#handinfo) | struct | The information that the robot hand reported |

---

## enum `HandSide`

```cpp
enum class HandSide {
  Left  = 0,
  Right = 1,
};
```

---

## enum `Finger`

```cpp
enum class Finger {
  Thumb  = 0,
  Index  = 1,
  Middle = 2,
  Ring   = 3,
  Baby   = 4,
};

constexpr const char* to_string(Finger finger) noexcept;
```

The kind of finger. The `to_string()` function returns the enum name, such as `"Thumb"`.

---

## enum `TactileArea`

```cpp
enum class TactileArea {
  Thumb  = 0,
  Index  = 1,
  Middle = 2,
  Ring   = 3,
  Baby   = 4,
  Palm   = 5,
};

constexpr const char* to_string(TactileArea area) noexcept;
```

The kind of tactile sensor area. The `Thumb` to `Baby` values have the same numbers as the [`Finger`](#enum-finger)
values of the same name. You pick an area's values in [`TactileState`](types_state.md#tactilestate) by this value.
The `to_string()` function returns the enum name, such as `"Palm"`.

---

## enum `HandModel`

```cpp
enum class HandModel {
  Gen2  = 0,
  Gen2B = 1,
};
```

The kinematics and the hard stiffness of the joint impedance depend on the model. AIDIN tells you the model when it
delivers the robot hand. The enum numbers in this file do not change.

### `to_string()`

```cpp
constexpr const char* to_string(HandModel model) noexcept;
```

Returns `"gen2"` or `"gen2b"`.

### `parse_hand_model()`

```cpp
constexpr std::optional<HandModel> parse_hand_model(std::string_view text) noexcept;
```

Reads `"gen2"` and `"gen2b"` in any letter case, and returns `std::nullopt` for any other string.

---

## `HandDescription`

The array lengths, orders and names of a robot hand model. You get it with
[`Hand::get_description()`](hand.md#handget_description). To get it from the model alone, without the robot hand, use
[`get_description()`](#get_description).

| Field | Type | Description | Gen2, Gen2B |
|---|---|---|---|
| `model` | `HandModel` | The model of the layout | `Gen2` or `Gen2B` |
| `actuator_count` | `std::size_t` | The number of actuators | `16` |
| `joint_count` | `std::size_t` | The number of joints, the passive joints included | `21` |
| `active_joint_count` | `std::size_t` | The number of active joints | `16` |
| `finger_count` | `std::size_t` | The number of fingers | `5` |
| `taxel_count` | `std::size_t` | The number of taxels in all tactile areas | `143` |
| `actuator_names` | `std::vector<std::string>` | Actuator names in actuator index order | `thumb_actuator0` to `baby_actuator3` |
| `joint_names` | `std::vector<std::string>` | Joint names in joint index order | `thumb_joint0` to `baby_joint4` |
| `frame_names` | `std::vector<std::string>` | CAN frame names. The order of the `link_health` field of [`Diagnostics`](types_diagnostics.md#diagnostics) | `position`, `velocity`, `current`, `status_word`, `thumb`, `index`, `middle`, `ring`, `baby`, `palm1_upper`, `palm1_lower`, `palm2` |
| `fingers` | `std::vector<Finger>` | The fingers that the model has, in order | `Thumb`, `Index`, `Middle`, `Ring`, `Baby` |
| `actuator_finger` | `std::vector<Finger>` | The finger of each actuator | The [actuator index](#actuator-index) table |
| `joint_finger` | `std::vector<Finger>` | The finger of each joint | The [joint index](#joint-index) table |
| `active_joints` | `std::vector<std::size_t>` | The joint index of each active joint. The order of joint commands | The [joint index](#joint-index) table |
| `passive_joints` | `std::vector<std::size_t>` | The joint indexes of the passive joints | `4`, `8`, `12`, `16`, `20` |
| `tactile_areas` | `std::vector<TactileArea>` | The tactile areas that the model has. The order of the values in [`TactileState`](types_state.md#tactilestate) | `Thumb`, `Index`, `Middle`, `Ring`, `Baby`, `Palm` |
| `tactile_area_sizes` | `std::vector<std::size_t>` | The number of taxels in each area, in the order of the `tactile_areas` field | `17`, `17`, `17`, `17`, `17`, `58` |
| `count_per_revolution` | `double` | Encoder count per motor revolution | `1024` |
| `rated_current_mA` | `double` | Rated current [mA]. The current at effort `1000` | `400` |
| `joint_lower_rad` | `std::vector<double>` | The lower limit of each joint [rad] | The lower limits in [12.1 Joint limits](../12_workspace_limits.md#1-joint-limits) |
| `joint_upper_rad` | `std::vector<double>` | The upper limit of each joint [rad] | The upper limits in [12.1 Joint limits](../12_workspace_limits.md#1-joint-limits) |
| `control_period_ms` | `double` | The period of the control and communication loop [ms] | `2.0` |

---

## `get_description()`

```cpp
const HandDescription& get_description(HandModel model);
```

Returns the [`HandDescription`](#handdescription) of the given model. Use it to set array lengths before you create a
[`Hand`](hand.md#hand) or without the robot hand.

**Parameters**     ｜ `model`: `Gen2` or `Gen2B`<br>
**Returns**        ｜ A `HandDescription` reference. The same object for the same model until the program ends<br>
**Throws**         ｜ E103: when the `model` argument is not a value of the `HandModel` enum<br>
**Notes**          ｜ [`Hand::get_description()`](hand.md#handget_description) returns the same object

---

## `HandInfo`

The information that the robot hand itself reported, which [`get_hand_info()`](hand.md#handget_hand_info) returns.
The SDK reads it at [`connect()`](hand.md#handconnect) and keeps it after [`disconnect()`](hand.md#handdisconnect).
A field that the robot hand did not report is an empty string or `std::nullopt`.

| Field | Type | Description |
|---|---|---|
| `serial_number` | `std::string` | The serial number of the robot hand |
| `firmware_version` | `std::string` | The version of the firmware code on the master board |
| `hand_model` | `std::optional<HandModel>` | The model that the robot hand reported. If it differs from the `hand_model` field of [`HandConfig`](types_config.md#handconfig), [`connect()`](hand.md#handconnect) refuses |

---

## Array conventions

The length of an array follows the count fields of [`HandDescription`](#handdescription).

| Data | Length | Gen2, Gen2B | Unit |
|---|---|---:|---|
| Actuator position | `actuator_count` | 16 | encoder count |
| Actuator velocity | `actuator_count` | 16 | rpm |
| Actuator current | `actuator_count` | 16 | mA |
| Actuator effort command · limit | `actuator_count` | 16 | 0.1% of rated current |
| Active joint command | `active_joint_count` | 16 | rad |
| Joint position | `joint_count` | 21 | rad |
| Joint velocity | `joint_count` | 21 | rad/s |
| Joint effort | `joint_count` | 21 | N·m |

There are 3 index spaces.

- **actuator index**: length `actuator_count`. The position, velocity and current of an actuator, the effort command
  and limit
- **active joint index**: length `active_joint_count`. Joint commands and the joint impedance stiffness. In Gen2 and
  Gen2B the active joint index groups by finger the same way as the actuator index, but the joint and the actuator at
  the same index do not mean the same rotation axis
- **joint index**: length `joint_count`. The position, velocity and effort of [`JointState`](types_state.md#jointstate). It
  includes the passive joints

The following tables show the layout of Gen2 and Gen2B.

### actuator index

| Index | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 | 12 | 13 | 14 | 15 |
|:---|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| Finger | T | T | T | T | I | I | I | M | M | M | R | R | R | B | B | B |

### active joint index

| Index | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 | 12 | 13 | 14 | 15 |
|:---|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| Finger | T | T | T | T | I | I | I | M | M | M | R | R | R | B | B | B |

### joint index

| Index | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 | 12 | 13 | 14 | 15 | 16 | 17 | 18 | 19 | 20 |
|:---|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| Finger | T | T | T | T | T | I | I | I | I | M | M | M | M | R | R | R | R | B | B | B | B |
| Active joint index | 0 | 1 | 2 | 3 | none | 4 | 5 | 6 | none | 7 | 8 | 9 | none | 10 | 11 | 12 | none | 13 | 14 | 15 | none |

T=Thumb · I=Index · M=Middle · R=Ring · B=Baby. The passive joint is the last slot of each finger group. It is not
a command target and arrives only as an observed value (`JointState`).
