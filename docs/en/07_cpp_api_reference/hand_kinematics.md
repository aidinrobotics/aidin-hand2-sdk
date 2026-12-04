[← C++ API Reference](../07_cpp_api_reference.md) | English | [한국어](../../ko/07_cpp_api_reference/hand_kinematics.md)

# `hand/hand_kinematics.hpp`

Conversion functions that work without a [`Hand`](hand.md#hand). Angles are in rad, actuators in encoder counts.
The first argument, `hand_model`, is the value you put into [`HandConfig`](types_config.md#handconfig).

- Array lengths: set by the [`HandDescription`](types_description.md#handdescription) of `hand_model`. Gen2 and
  Gen2B have 16 actuators, 21 joints and 16 active joints
- Two forms: one returns the result, and the other writes the result into its last argument. When the last
  argument already has the result length, the call allocates no memory
- Input of another length: throws E109 and leaves the last argument unchanged. The message names the argument and
  both lengths, as in `cannot compute kinematics: encoder has 15 values, expected 16`
- `hand_model` outside `HandModel`: E103 `cannot compute kinematics: hand_model must be HandModel::Gen2 or HandModel::Gen2B`

| Symbol | Description |
|---|---|
| [`fk_actuator_to_joint()`](#fk_actuator_to_joint) | `actuator_count` actuator encoders → `joint_count` joints |
| [`ik_joint_to_actuator()`](#ik_joint_to_actuator) | `active_joint_count` active joints → `actuator_count` actuator encoders |

---

### `fk_actuator_to_joint()`

```cpp
std::vector<double> fk_actuator_to_joint(
    HandModel hand_model, const std::vector<int>& encoder);
void fk_actuator_to_joint(
    HandModel hand_model, const std::vector<int>& encoder, std::vector<double>& joint);
```

Computes joint angles from encoder values. Each finger has one passive joint `q4`, and the result
includes it.

**Parameters**     ｜ `hand_model`: the robot hand's model · `encoder`:
[`actuator_count`](types_description.md#handdescription) actuator encoder counts · `joint`: the vector that
receives the result<br>
**Returns**        ｜ `joint_count` joint angles [rad]. The form that takes `joint` writes them into `joint`<br>
**Throws**         ｜ E103 · E109 (the `encoder` length is not `actuator_count`)

---

### `ik_joint_to_actuator()`

```cpp
std::vector<int> ik_joint_to_actuator(
    HandModel hand_model, const std::vector<double>& active_joint);
void ik_joint_to_actuator(
    HandModel hand_model, const std::vector<double>& active_joint, std::vector<int>& encoder);
```

Computes encoder values from active joint angles.

**Parameters**     ｜ `hand_model`: the robot hand's model · `active_joint`:
[`active_joint_count`](types_description.md#handdescription) active joint angles [rad] · `encoder`: the vector
that receives the result<br>
**Returns**        ｜ `actuator_count` actuator encoder counts. The form that takes `encoder` writes them into
`encoder`<br>
**Throws**         ｜ E103 · E109 (the `active_joint` length is not `active_joint_count`)
