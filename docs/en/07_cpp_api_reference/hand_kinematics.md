[← C++ API Reference](../07_cpp_api_reference.md) | English | [한국어](../../ko/07_cpp_api_reference/hand_kinematics.md)

# `hand/hand_kinematics.hpp`

Conversion functions that work without a [`Hand`](hand.md#hand). Angles are in rad, actuators in encoder counts.
The first argument, `hand_model`, is the value you put into [`HandConfig`](types_config.md#handconfig). The functions
write the result into the last argument and leave the last argument unchanged when they throw.

| Symbol | Description |
|---|---|
| [`fk_actuator_to_joint()`](#fk_actuator_to_joint) | Actuator encoders → joint angles |
| [`ik_joint_to_actuator()`](#ik_joint_to_actuator) | Active joint angles → actuator encoders |

---

### `fk_actuator_to_joint()`

```cpp
void fk_actuator_to_joint(
    HandModel hand_model, const std::vector<int>& encoder, std::vector<double>& joint);
```

Computes joint angles from encoder values and writes them into `joint`. The result includes the passive joint angles.

**Parameters**     ｜ `hand_model`: the robot hand's model · `encoder`:
[`actuator_count`](types_description.md#handdescription) actuator encoder counts · `joint`: the vector that
receives `joint_count` joint angles [rad]<br>
**Throws**         ｜ E103 (the `hand_model` argument holds a value outside `HandModel`) · E109 (the `encoder` length is not `actuator_count`)

---

### `ik_joint_to_actuator()`

```cpp
void ik_joint_to_actuator(
    HandModel hand_model, const std::vector<double>& active_joint, std::vector<int>& encoder);
```

Computes encoder values from active joint angles and writes them into `encoder`.

**Parameters**     ｜ `hand_model`: the robot hand's model · `active_joint`:
[`active_joint_count`](types_description.md#handdescription) active joint angles [rad] · `encoder`: the vector
that receives `actuator_count` actuator encoder counts<br>
**Throws**         ｜ E103 (the `hand_model` argument holds a value outside `HandModel`) · E109 (the `active_joint` length is not `active_joint_count`)
