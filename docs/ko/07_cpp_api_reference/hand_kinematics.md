[← C++ API Reference](../07_cpp_api_reference.md) | [English](../../en/07_cpp_api_reference/hand_kinematics.md) | 한국어

# `hand/hand_kinematics.hpp`

[`Hand`](hand.md#hand) 없이 쓰는 변환 함수입니다. 각도는 rad, actuator는 encoder count입니다.
[`HandConfig`](types_config.md#handconfig)의 `hand_model` 필드와 같은 값을 `hand_model` 인자로 넘깁니다.

- 배열 길이: `hand_model` 인자의 [`HandDescription`](types_description.md#handdescription)이 정함. Gen2·Gen2B는
  actuator 16개, joint 21개, active joint 16개
- 두 형태: 결과를 반환하는 형태와 결과를 마지막 인자에 쓰는 형태. 마지막 인자가 이미 결과 길이이면 메모리를
  할당하지 않음
- 입력 길이가 다름: E109를 던지고 마지막 인자는 바꾸지 않음. 메시지는
  `cannot compute kinematics: encoder has 15 values, expected 16`처럼 인자 이름과 두 길이를 담음
- `hand_model` 인자가 `HandModel` 범위 밖: E103 `cannot compute kinematics: hand_model must be HandModel::Gen2 or HandModel::Gen2B`

| 심볼 | 설명 |
|---|---|
| [`fk_actuator_to_joint()`](#fk_actuator_to_joint) | actuator encoder `actuator_count`개 → joint `joint_count`개 |
| [`ik_joint_to_actuator()`](#ik_joint_to_actuator) | active joint `active_joint_count`개 → actuator encoder `actuator_count`개 |

---

### `fk_actuator_to_joint()`

```cpp
std::vector<double> fk_actuator_to_joint(
    HandModel hand_model, const std::vector<int>& encoder);
void fk_actuator_to_joint(
    HandModel hand_model, const std::vector<int>& encoder, std::vector<double>& joint);
```

encoder 값에서 joint 각도를 계산합니다. finger마다 passive joint `q4`가
하나씩 있고, 이 값도 결과에 포함됩니다.

**Parameters**     ｜ `hand_model`: 로봇 핸드 모델 · `encoder`: actuator encoder count
[`actuator_count`](types_description.md#handdescription)개 · `joint`: 결과를 받을 vector<br>
**Returns**        ｜ joint 각도 `joint_count`개 [rad]. `joint` 인자를 받는 형태는 `joint` 인자에 씀<br>
**Throws**         ｜ E103 · E109(`encoder` 길이가 `actuator_count`와 다름)

---

### `ik_joint_to_actuator()`

```cpp
std::vector<int> ik_joint_to_actuator(
    HandModel hand_model, const std::vector<double>& active_joint);
void ik_joint_to_actuator(
    HandModel hand_model, const std::vector<double>& active_joint, std::vector<int>& encoder);
```

active joint 각도에서 encoder 값을 계산합니다.

**Parameters**     ｜ `hand_model`: 로봇 핸드 모델 · `active_joint`: active joint 각도
[`active_joint_count`](types_description.md#handdescription)개 [rad] · `encoder`: 결과를 받을 vector<br>
**Returns**        ｜ actuator encoder count `actuator_count`개. `encoder` 인자를 받는 형태는 `encoder` 인자에 씀<br>
**Throws**         ｜ E103 · E109(`active_joint` 길이가 `active_joint_count`와 다름)
