[← C++ API Reference](../07_cpp_api_reference.md) | English | [한국어](../../ko/07_cpp_api_reference/types_description.md)

# `types/description.hpp`

| Symbol | Kind | Description |
|---|---|---|
| [`HandSide`](#handside-enum) | enum | The side of the robot hand (left or right) |
| [`Finger`](#finger-enum) | enum | The kind of finger |
| [`TactileArea`](#tactilearea-enum) | enum | The kind of tactile area |
| [`HandModel`](#handmodel-enum) | enum | The robot hand model |
| [`HandDescription`](#handdescription-struct) | struct | The array lengths, orders and names of a model |
| [`HandInfo`](#handinfo-struct) | struct | The information that the robot hand itself reported |
| [`parse_hand_model()`](#parse_hand_model-function) | function | String → `HandModel` value |
| [`get_description()`](#get_description-function) | function | `HandModel` value → `HandDescription` struct |

The enum values in this document do not change, and a new value uses the next number.

---

## `HandSide` enum

```cpp
enum class HandSide {
  Left  = 0,
  Right = 1,
};
```

---

## `Finger` enum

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

The kind of finger. The `to_string()` function returns the name of the enum value, such as `"Thumb"`.

---

## `TactileArea` enum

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

The kind of tactile sensor area. The `Thumb` to `Baby` values have the same numbers as the [`Finger`](#finger-enum)
enum values of the same name. You read the values of a tactile area from a
[`TactileState`](types_state.md#tactilestate-class) object by specifying the area with a `TactileArea` value. The `to_string()`
function returns the name of the enum value, such as `"Palm"`.

---

## `HandModel` enum

```cpp
enum class HandModel {
  Gen2  = 0,
  Gen2B = 1,
};

constexpr const char* to_string(HandModel model) noexcept;
```

The kinematics and the maximum stiffness of the joint impedance depend on the `HandModel` value. AIDIN tells you the
model of the robot hand when it delivers the robot hand. The `to_string()` function returns `"gen2"` or `"gen2b"`.

---

## `HandDescription` struct

The array lengths, orders and names of a robot hand model. You read it with the
[`Hand::get_description()`](hand.md#handget_description) function. To read it without a `Hand` object, pass a `HandModel` enum value to the
[`get_description()`](#get_description-function) function.

| Field | Type | Description | Value |
|---|---|---|---|
| `model` | [`HandModel`](#handmodel-enum) | The robot hand model | `Gen2` or `Gen2B` |
| `actuator_count` | `std::size_t` | The number of actuators | `16` |
| `joint_count` | `std::size_t` | The number of joints, including the passive joints | `21` |
| `active_joint_count` | `std::size_t` | The number of active joints | `16` |
| `finger_count` | `std::size_t` | The number of fingers | `5` |
| `taxel_count` | `std::size_t` | The number of taxels in all tactile areas | `143` |
| `actuator_names` | `std::vector<std::string>` | The actuator names in actuator index order | `thumb_actuator0` to `baby_actuator3` |
| `joint_names` | `std::vector<std::string>` | The joint names in joint index order | `thumb_joint0` to `baby_joint4` |
| `receive_names` | `std::vector<std::string>` | The names of the receive data kinds<br>The order of the receive fields of the [`CommsHealth`](types_diagnostics.md#commshealth-struct) struct | `position`·`velocity`·`current`·`status`·`thumb`·`index`·`middle`·`ring`·`baby`·`palm1_upper`·`palm1_lower`·`palm2` |
| `transmit_names` | `std::vector<std::string>` | The names of the transmit data kinds<br>The order of the transmit fields of the [`CommsHealth`](types_diagnostics.md#commshealth-struct) struct | `command` |
| `fingers` | [`std::vector<Finger>`](#finger-enum) | The `Finger` enum values that the robot hand has, and their order | `Thumb`·`Index`·`Middle`·`Ring`·`Baby` |
| `actuator_finger` | [`std::vector<Finger>`](#finger-enum) | `actuator_finger[i]`: the `Finger` enum value that actuator index `i` belongs to<br>Length: `actuator_count` | Element 0\~3: `Thumb`<br>Element 4\~6: `Index`<br>Element 7\~9: `Middle`<br>Element 10\~12: `Ring`<br>Element 13\~15: `Baby` |
| `joint_finger` | [`std::vector<Finger>`](#finger-enum) | `joint_finger[i]`: the `Finger` enum value that joint index `i` belongs to<br>Length: `joint_count` | Element 0\~4: `Thumb`<br>Element 5\~8: `Index`<br>Element 9\~12: `Middle`<br>Element 13\~16: `Ring`<br>Element 17\~20: `Baby` |
| `active_joints` | `std::vector<std::size_t>` | `active_joints[i]`: the joint index that corresponds to element `i` of a joint command<br>Length: `active_joint_count` | `0`·`1`·`2`·`3`·`5`·`6`·`7`·`9`·`10`·`11`·`13`·`14`·`15`·`17`·`18`·`19` |
| `passive_joints` | `std::vector<std::size_t>` | `passive_joints[i]`: the joint index of the passive joint that corresponds to `fingers[i]`<br>Length: `finger_count` | `Thumb`: index 4<br>`Index`: index 8<br>`Middle`: index 12<br>`Ring`: index 16<br>`Baby`: index 20 |
| `tactile_areas` | [`std::vector<TactileArea>`](#tactilearea-enum) | The `TactileArea` enum values that the robot hand has, and their order<br>The order of the values of a [`TactileState`](types_state.md#tactilestate-class) object | `Thumb`·`Index`·`Middle`·`Ring`·`Baby`·`Palm` |
| `tactile_area_sizes` | `std::vector<std::size_t>` | The number of taxels of each area, in the same order as the `tactile_areas` field | `17`·`17`·`17`·`17`·`17`·`58` |

You read an array field by index. The following example prints the name, the `Finger` value and the angle of each joint.

```cpp
const ah2::HandDescription& description = hand.get_description();

ah2::HandState state(description);
hand.get_state(state);

for (std::size_t joint = 0; joint < description.joint_count; ++joint) {
  std::printf("%s (%s): %.3f rad\n", description.joint_names[joint].c_str(),
              ah2::to_string(description.joint_finger[joint]),
              state.joints.position_rad[joint]);
}
```

---

## `HandInfo` struct

The information that the robot hand itself reported, which the [`get_hand_info()`](hand.md#handget_hand_info) function returns.
The [`connect()`](hand.md#handconnect) function reads it from the robot hand, and the values remain after you call the
[`disconnect()`](hand.md#handdisconnect) function. A field that the robot hand did not report is an empty string or `std::nullopt`.

| Field | Type | Description |
|---|---|---|
| `serial_number` | `std::string` | The serial number of the robot hand |
| `firmware_version` | `std::string` | The version of the firmware code on the master board |
| `hand_model` | [`std::optional<HandModel>`](#handmodel-enum) | The model that the robot hand reported<br>Differs from the `hand_model` field of the [`HandConfig`](types_config.md#handconfig-struct) struct: an E111 exception from the `connect()` function |

---

## `parse_hand_model()` function

```cpp
constexpr std::optional<HandModel> parse_hand_model(std::string_view text) noexcept;
```

Returns the `Gen2` value when the `text` argument is `"gen2"` and the `Gen2B` value when it is `"gen2b"` (letter case is
ignored), and returns `std::nullopt` for any other string.

---

## `get_description()` function

```cpp
const HandDescription& get_description(HandModel model);
```

Returns the [`HandDescription`](#handdescription-struct) struct of the model that you pass as the `model` argument. You can call
it without a [`Hand`](hand.md#hand-class) object.

**Parameters**     ｜ `model`: `Gen2` or `Gen2B`<br>
**Returns**        ｜ A reference to a `HandDescription` object. For the same model, the same object until the program ends<br>
**Throws**         ｜ E103 (`model` is a value that `HandModel` does not define)<br>
**Notes**          ｜ The [`Hand::get_description()`](hand.md#handget_description) function returns the same object

---

## Array conventions

The length of an array equals the value of a count field of the [`HandDescription`](#handdescription-struct) struct.

| Data | Length | Value | Unit |
|---|---|---:|---|
| Actuator position | `actuator_count` | 16 | encoder count |
| Actuator velocity | `actuator_count` | 16 | rpm |
| Actuator current | `actuator_count` | 16 | mA |
| Actuator effort command · max effort | `actuator_count` | 16 | 0.1% of rated current |
| Active joint command | `active_joint_count` | 16 | rad |
| Joint angle | `joint_count` | 21 | rad |
| Joint velocity | `joint_count` | 21 | rad/s |
| Joint estimated torque | `joint_count` | 21 | N·m |

There are 3 index spaces.

- **Actuator index**: length `actuator_count`. The position, velocity and current of the actuators, the effort command, and the
  max effort
- **Active joint index**: length `active_joint_count`. The joint command and the stiffness of the joint impedance controller.
  The grouping by finger is the same as for the actuator index, but a joint and an actuator at the same index do not correspond to
  each other
- **Joint index**: length `joint_count`. The angle, velocity and estimated torque of the
  [`JointState`](types_state.md#jointstate-struct) struct. It includes the passive joints

The names of the joints and actuators that correspond to each index are in the tables of [1.2.1 All joints](../01_specification.md#21-all-joints),
[1.2.2 Active joints](../01_specification.md#22-active-joints), and [1.2.3 Actuators](../01_specification.md#23-actuators).
A passive joint is the last joint index of each finger, it is not part of a joint command, and you can only read its value from the
`JointState` struct.
