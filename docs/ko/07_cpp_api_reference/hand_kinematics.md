[← C++ API Reference](../07_cpp_api_reference.md) | [English](../../en/07_cpp_api_reference/hand_kinematics.md) | 한국어

# `hand/hand_kinematics.hpp`

[`Hand`](hand.md#hand-클래스) 객체 없이 사용하는 변환 함수입니다. 각도는 rad, 액추에이터는 엔코더 카운트입니다.
[`HandConfig`](types_config.md#handconfig-구조체)의 `hand_model` 필드와 같은 값을 `hand_model` 인자로 전달합니다. 결과는
마지막 인자에 쓰고, 예외를 던지면 마지막 인자에 값을 쓰지 않습니다.

| 심볼 | 종류 | 설명 |
|---|---|---|
| [`fk_actuator_to_joint()`](#fk_actuator_to_joint-함수) | 함수 | 액추에이터 엔코더 → 관절 각도 |
| [`ik_joint_to_actuator()`](#ik_joint_to_actuator-함수) | 함수 | 능동 관절(active joint) 각도 → 액추에이터 엔코더 |

---

## `fk_actuator_to_joint()` 함수

```cpp
void fk_actuator_to_joint(
    HandModel hand_model, const std::vector<int>& encoder, std::vector<double>& joint);
```

엔코더 값에서 관절 각도를 계산해 `joint` 인자에 씁니다. 수동 관절(passive joint) 각도도 결과에 포함됩니다.

**Parameters**     ｜ `hand_model`: 로봇 핸드 모델 · `encoder`: 길이
[`actuator_count`](types_description.md#handdescription-구조체)의 액추에이터 엔코더 카운트 · `joint`: 길이 `joint_count`의
관절 각도[rad]를 받을 vector<br>
**Throws**         ｜ E103(`hand_model` 인자가 `HandModel`에 없는 값) · E109(`encoder` 길이가 `actuator_count`와 다름)<br>
**Notes**          ｜ `encoder` 값의 범위는 검사하지 않습니다

---

## `ik_joint_to_actuator()` 함수

```cpp
void ik_joint_to_actuator(
    HandModel hand_model, const std::vector<double>& active_joint, std::vector<int>& encoder);
```

능동 관절(active joint) 각도에서 엔코더 값을 계산해 `encoder` 인자에 씁니다.

**Parameters**     ｜ `hand_model`: 로봇 핸드 모델 · `active_joint`: 길이
[`active_joint_count`](types_description.md#handdescription-구조체)의 능동 관절 각도[rad] · `encoder`: 길이
`actuator_count`의 액추에이터 엔코더 카운트를 받을 vector<br>
**Throws**         ｜ E103(`hand_model` 인자가 `HandModel`에 없는 값) · E109(`active_joint` 길이가 `active_joint_count`와 다름)<br>
**Notes**          ｜ `active_joint` 값이 관절 범위 안에 있는지, NaN이 아닌지는 검사하지 않습니다
