[← C++ API Reference](../07_cpp_api_reference.md) | English | [한국어](../../ko/07_cpp_api_reference/hand_kinematics.md)

# `hand/hand_kinematics.hpp`

The kinematics functions convert between joint space and actuator space, and you call them without a
[`Hand`](hand.md#hand-class) object. Joint angles are in rad and actuator positions are in encoder counts.
Pass the same value as the `hand_model` field of the [`HandConfig`](types_config.md#handconfig-struct) struct
as the `hand_model` argument. The conversion functions write the result into the last argument, and when
they throw an exception they do not write a value into the last argument.

| Symbol | Kind | Description |
|---|---|---|
| [`fk_actuator_to_joint()`](#fk_actuator_to_joint-function) | function | Encoder counts → joint angles |
| [`ik_joint_to_actuator()`](#ik_joint_to_actuator-function) | function | Active joint angles → encoder counts |

---

## `fk_actuator_to_joint()` function

```cpp
void fk_actuator_to_joint(
    HandModel hand_model, const std::vector<int>& encoder, std::vector<double>& joint);
```

Converts encoder counts to joint angles and writes them into the `joint` argument. The result includes the angles of
the passive joints.

**Parameters**     ｜ `hand_model`: the robot hand model · `encoder`: encoder counts, with a length equal to the
[`actuator_count`](types_description.md#handdescription-struct) field · `joint`: the vector that receives the joint
angles [rad], with a length equal to the `joint_count` field<br>
**Throws**         ｜ E103 (`hand_model` is a value that `HandModel` does not have) · E109 (the length of `encoder`
differs from the `actuator_count` field)<br>
**Notes**          ｜ The function does not throw when a value of the `encoder` argument is out of range

---

## `ik_joint_to_actuator()` function

```cpp
void ik_joint_to_actuator(
    HandModel hand_model, const std::vector<double>& active_joint, std::vector<int>& encoder);
```

Converts active joint angles to encoder counts and writes them into the `encoder` argument.

**Parameters**     ｜ `hand_model`: the robot hand model · `active_joint`: the active joint angles [rad], with a
length equal to the [`active_joint_count`](types_description.md#handdescription-struct) field · `encoder`: the vector
that receives the encoder counts, with a length equal to the `actuator_count` field<br>
**Throws**         ｜ E103 (`hand_model` is a value that `HandModel` does not have) · E109 (the length of
`active_joint` differs from the `active_joint_count` field)<br>
**Notes**          ｜ The function does not throw when a value of the `active_joint` argument is outside the joint range or
is NaN
