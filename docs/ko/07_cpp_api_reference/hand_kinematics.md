[← C++ API Reference](../07_cpp_api_reference.md) | [English](../../en/07_cpp_api_reference/hand_kinematics.md) | 한국어

# `hand/hand_kinematics.hpp`

[`Hand`](hand.md#hand) 없이 사용하는 변환 함수입니다. 각도는 rad, actuator는 encoder count입니다.
[`HandConfig`](types_config.md#handconfig)의 `hand_model` 필드와 같은 값을 `hand_model` 인자로 넘깁니다. 결과는
마지막 인자에 쓰고, 예외를 던지면 마지막 인자를 바꾸지 않습니다.

| 심볼 | 설명 |
|---|---|
| [`fk_actuator_to_joint()`](#fk_actuator_to_joint) | actuator encoder → joint 각도 |
| [`ik_joint_to_actuator()`](#ik_joint_to_actuator) | active joint 각도 → actuator encoder |

---

### `fk_actuator_to_joint()`

```cpp
void fk_actuator_to_joint(
    HandModel hand_model, const std::vector<int>& encoder, std::vector<double>& joint);
```

encoder 값에서 joint 각도를 계산해 `joint` 인자에 씁니다. passive joint 각도도 결과에 포함됩니다.

**Parameters**     ｜ `hand_model`: 로봇 핸드 모델 · `encoder`: 길이
[`actuator_count`](types_description.md#handdescription)의 actuator encoder count · `joint`: 길이 `joint_count`의
joint 각도[rad]를 받을 vector<br>
**Throws**         ｜ E103(`hand_model` 인자가 `HandModel`에 없는 값) · E109(`encoder` 길이가 `actuator_count`와 다름)

---

### `ik_joint_to_actuator()`

```cpp
void ik_joint_to_actuator(
    HandModel hand_model, const std::vector<double>& active_joint, std::vector<int>& encoder);
```

active joint 각도에서 encoder 값을 계산해 `encoder` 인자에 씁니다.

**Parameters**     ｜ `hand_model`: 로봇 핸드 모델 · `active_joint`: 길이
[`active_joint_count`](types_description.md#handdescription)의 active joint 각도[rad] · `encoder`: 길이
`actuator_count`의 actuator encoder count를 받을 vector<br>
**Throws**         ｜ E103(`hand_model` 인자가 `HandModel`에 없는 값) · E109(`active_joint` 길이가 `active_joint_count`와 다름)
