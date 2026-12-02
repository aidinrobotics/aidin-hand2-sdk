[← C++ API Reference](../07_cpp_api_reference.md) | [English](../../en/07_cpp_api_reference/types_command.md) | 한국어

# `types/command.hpp`

| 심볼 | 종류 | 설명 |
|---|---|---|
| [`CommandMode`](#enum-commandmode) | enum | 활성 controller |
| [`Idle`](#idle) | struct | 모든 actuator의 effort를 `0`으로 |
| [`JointPositionCommand`](#jointpositioncommand) | struct | joint 위치 목표 |
| [`JointImpedanceCommand`](#jointimpedancecommand) | struct | joint impedance 목표 |
| [`ActuatorPositionCommand`](#actuatorpositioncommand) | struct | actuator 위치 목표 |
| [`ActuatorEffortCommand`](#actuatoreffortcommand) | struct | actuator effort 목표 |

---

## enum `CommandMode`

```cpp
enum class CommandMode {
  Idle             = 0,
  JointPosition    = 1,
  JointImpedance   = 2,
  ActuatorPosition = 3,
  ActuatorEffort   = 4,
};

constexpr const char* to_string(CommandMode mode) noexcept;
```

[`set_command()`](hand.md#handset_command) 인자 type과 1:1입니다. [`get_command_mode()`](hand.md#handget_command_mode)가
반환하고, [`CommandedState::controller_input_mode`](types_state.md#commandedstate) 필드에 담깁니다. 각 값은 바뀌지
않으며, mode가 추가되면 다음 번호를 씁니다.

---

## `Idle`

```cpp
struct Idle {};
```

멤버가 없습니다. 모든 actuator의 effort를 `0`으로 보냅니다. actuator는 enable된 채로 남으므로 직접
관절을 움직이면 약간 저항이 느껴집니다. 힘을 완전히 빼려면 [`stop()`](hand.md#handstop)을 쓰십시오.

---

## `JointPositionCommand`

| 필드 | 타입 | 단위 | 설명 |
|---|---|---|---|
| `target` | `std::array<double, kActiveJointCount>` | rad | active joint 위치 목표 16개 |

---

### `JointPositionCommand::clamp()`

```cpp
void clamp();
```

`target` 필드를 finger별 동작 범위 안으로 투영합니다.

**Notes**          ｜ [`set_command()`](hand.md#handset_command)가 joint 명령을 받을 때 같은 투영을
수행하므로, 보내기 전에 결과를 미리 확인할 때만 직접 호출하십시오. 범위 모델은
[Joint 동작 범위](../12_workspace_limits.md)에 있습니다.

---

## `JointImpedanceCommand`

| 필드 | 타입 | 단위 | 설명 |
|---|---|---|---|
| `target` | `std::array<double, kActiveJointCount>` | rad | active joint 위치 목표 16개 |

gain은 명령이 아니라
[`ControllerConfig::JointImpedanceController`](types_config.md#controllerconfigjointimpedancecontroller)에 있습니다.

---

### `JointImpedanceCommand::clamp()`

```cpp
void clamp();
```

[`JointPositionCommand::clamp()`](#jointpositioncommandclamp)와 같습니다.

---

## `ActuatorPositionCommand`

| 필드 | 타입 | 단위 | 설명 |
|---|---|---|---|
| `target` | `std::array<double, kActuatorCount>` | encoder count | actuator 위치 목표 16개 |

---

## `ActuatorEffortCommand`

| 필드 | 타입 | 단위 | 설명 |
|---|---|---|---|
| `target` | `std::array<double, kActuatorCount>` | 정격 전류의 0.1% | effort 목표 16개 |

부호가 방향이고, 크기는 `max_effort` 값까지만 나갑니다. 정격 전류는 모든 actuator가 400 mA이므로
`1000`(100%)이 400 mA에 해당합니다.

---

## 검사

아래 중 하나라도 걸리면 명령 전체가 버려지고 직전 명령이 그대로 유지됩니다.

| 조건 | 결과 |
|---|---|
| `target` 필드에 NaN 또는 Inf | 예외 없음. warning log, `Diagnostics::nan_command_count` 증가 |
| `ActuatorPositionCommand::target`이 `int32` 범위 밖 | 예외 없음. warning log, `Diagnostics::nan_command_count` 증가 |
| `homing_state != Succeeded` ([`Idle`](#idle) 제외) | `WrongCallOrder` |
