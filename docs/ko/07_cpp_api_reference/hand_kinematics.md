[← C++ API Reference](../07_cpp_api_reference.md) | [English](../../en/07_cpp_api_reference/hand_kinematics.md) | 한국어

# `hand/hand_kinematics.hpp`

kinematics 함수는 관절 공간과 액추에이터 공간을 변환하는 함수이고, [`Hand`](hand.md#hand-클래스) 객체 없이 호출합니다.
관절 각도의 단위는 rad, 액추에이터 위치의 단위는 엔코더 카운트입니다.
[`HandConfig`](types_config.md#handconfig-구조체) 구조체의 `hand_model` 필드와 같은 값을 `hand_model` 인자로 전달합니다.
변환 함수는 결과를 마지막 인자에 쓰고, 예외를 던지면 마지막 인자에 값을 쓰지 않습니다.

| 심볼 | 종류 | 설명 |
|---|---|---|
| [`fk_actuator_to_joint()`](#fk_actuator_to_joint-함수) | 함수 | 엔코더 카운트 → 관절 각도 |
| [`ik_joint_to_actuator()`](#ik_joint_to_actuator-함수) | 함수 | 능동 관절(active joint) 각도 → 엔코더 카운트 |

---

## `fk_actuator_to_joint()` 함수

```cpp
void fk_actuator_to_joint(
    HandModel hand_model, const std::vector<int>& encoder, std::vector<double>& joint);
```

엔코더 카운트를 관절 각도로 변환해 `joint` 인자에 씁니다. 결과는 수동 관절(passive joint)의 각도를 포함합니다.

**Parameters**     ｜ `hand_model`: 로봇 핸드 모델 · `encoder`: 엔코더 카운트, 길이는
[`actuator_count`](types_description.md#handdescription-구조체) 필드 값 · `joint`: 관절 각도 [rad]를 쓸 vector, 길이는
`joint_count` 필드 값<br>
**Throws**         ｜ E103(`hand_model`이 `HandModel`에 없는 값인 경우) · E109(`encoder`의 길이가
`actuator_count` 필드 값과 다른 경우)<br>
**Notes**          ｜ `encoder` 인자의 값이 범위 밖이어도 예외를 던지지 않습니다

---

## `ik_joint_to_actuator()` 함수

```cpp
void ik_joint_to_actuator(
    HandModel hand_model, const std::vector<double>& active_joint, std::vector<int>& encoder);
```

능동 관절(active joint) 각도를 엔코더 카운트로 변환해 `encoder` 인자에 씁니다.

**Parameters**     ｜ `hand_model`: 로봇 핸드 모델 · `active_joint`: 능동 관절 각도 [rad], 길이는
[`active_joint_count`](types_description.md#handdescription-구조체) 필드 값 · `encoder`: 엔코더 카운트를 쓸 vector, 길이는
`actuator_count` 필드 값<br>
**Throws**         ｜ E103(`hand_model`이 `HandModel`에 없는 값인 경우) · E109(`active_joint`의 길이가
`active_joint_count` 필드 값과 다른 경우)<br>
**Notes**          ｜ `active_joint` 인자의 값이 관절 범위 밖이거나 NaN이어도 예외를 던지지 않습니다
