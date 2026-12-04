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
반환하고, [`CommandedState::command_mode`](types_state.md#commandedstate) 필드에 담깁니다. 각 값은 바뀌지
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
| `target` | `std::vector<double>` | rad | active joint별 위치 목표, [`active_joint_count`](types_description.md#handdescription)개 |

---

### `JointPositionCommand::JointPositionCommand()`

```cpp
explicit JointPositionCommand(const HandDescription& description);
JointPositionCommand() = delete;
```

`target` 필드에 `description`의 `active_joint_count` 값만큼 `0`을 담은 명령을 만듭니다.

**Parameters**     ｜ `description`: 명령을 보낼 로봇 핸드의 [`HandDescription`](types_description.md#handdescription)<br>
**Notes**          ｜ 기본 생성자는 없으므로 `JointPositionCommand command(hand.get_description());`처럼 만드십시오

---

### `JointPositionCommand::clamp()`

```cpp
void clamp(const HandDescription& description);
```

`target` 필드를 finger별 동작 범위 안으로 투영합니다. `target` 필드의 길이가 `description`의 `active_joint_count`
값과 다르면 `target` 필드를 바꾸지 않고 E109를 던집니다. Gen2에서 `target` 필드의 값이 21개이면 예외 message는
다음과 같습니다.

```text
[E109] cannot clamp command: target has 21 values, expected 16
```

**Parameters**     ｜ `description`: 명령을 보낼 로봇 핸드의 `HandDescription`<br>
**Throws**         ｜ E109<br>
**Notes**          ｜ [`set_command()`](hand.md#handset_command)가 같은 투영을 하므로, 보내기 전에 결과를 확인할
때만 직접 호출하십시오. 범위 모델은 [Joint 동작 범위](../12_workspace_limits.md)에 있습니다

---

## `JointImpedanceCommand`

| 필드 | 타입 | 단위 | 설명 |
|---|---|---|---|
| `target` | `std::vector<double>` | rad | active joint별 위치 목표, [`active_joint_count`](types_description.md#handdescription)개 |

gain은 명령이 아니라 [`JointImpedanceConfig`](types_config.md#jointimpedanceconfig)에 있고
[`set_controller_config()`](hand.md#handset_controller_config)로 정합니다.

---

### `JointImpedanceCommand::JointImpedanceCommand()`

```cpp
explicit JointImpedanceCommand(const HandDescription& description);
JointImpedanceCommand() = delete;
```

`target` 필드에 `description`의 `active_joint_count` 값만큼 `0`을 담은 명령을 만듭니다.

**Parameters**     ｜ `description`: 명령을 보낼 로봇 핸드의 [`HandDescription`](types_description.md#handdescription)<br>
**Notes**          ｜ 기본 생성자는 없으므로 `JointImpedanceCommand command(hand.get_description());`처럼 만드십시오

---

### `JointImpedanceCommand::clamp()`

```cpp
void clamp(const HandDescription& description);
```

[`JointPositionCommand::clamp()`](#jointpositioncommandclamp)와 같습니다.

---

## `ActuatorPositionCommand`

| 필드 | 타입 | 단위 | 설명 |
|---|---|---|---|
| `target` | `std::vector<double>` | encoder count | actuator별 위치 목표, [`actuator_count`](types_description.md#handdescription)개 |

`1000`보다 작은 값은 `1000`으로 올려서 보냅니다.

---

### `ActuatorPositionCommand::ActuatorPositionCommand()`

```cpp
explicit ActuatorPositionCommand(const HandDescription& description);
ActuatorPositionCommand() = delete;
```

`target` 필드에 `description`의 `actuator_count` 값만큼 `0`을 담은 명령을 만듭니다.

**Parameters**     ｜ `description`: 명령을 보낼 로봇 핸드의 [`HandDescription`](types_description.md#handdescription)<br>
**Notes**          ｜ 기본 생성자는 없으므로 `ActuatorPositionCommand command(hand.get_description());`처럼 만드십시오

---

## `ActuatorEffortCommand`

| 필드 | 타입 | 단위 | 설명 |
|---|---|---|---|
| `target` | `std::vector<double>` | 정격 전류의 0.1% | actuator별 effort 목표, [`actuator_count`](types_description.md#handdescription)개 |

부호가 방향이고, 크기는 `max_effort` 값까지만 나갑니다. 정격 전류는
[`HandDescription`](types_description.md#handdescription)의 `rated_current_A` 필드 값이고 Gen2·Gen2B에서는
0.4 A이므로 `1000`(100%)이 400 mA에 해당합니다.

---

### `ActuatorEffortCommand::ActuatorEffortCommand()`

```cpp
explicit ActuatorEffortCommand(const HandDescription& description);
ActuatorEffortCommand() = delete;
```

`target` 필드에 `description`의 `actuator_count` 값만큼 `0`을 담은 명령을 만듭니다.

**Parameters**     ｜ `description`: 명령을 보낼 로봇 핸드의 [`HandDescription`](types_description.md#handdescription)<br>
**Notes**          ｜ 기본 생성자는 없으므로 `ActuatorEffortCommand command(hand.get_description());`처럼 만드십시오

---

## 검사

[`set_command()`](hand.md#handset_command)는 `target` 필드의 길이를 먼저 검사합니다. 길이가 joint 명령은
`active_joint_count`, actuator 명령은 `actuator_count` 값과 다르면 E109를 던지고 직전 명령을 유지합니다. 이 검사는
lifecycle 검사보다 먼저 하므로 어느 lifecycle 상태에서 호출해도 E109를 던지고,
[`Diagnostics`](types_diagnostics.md#diagnostics)의 `rejected_command_count` 필드는 늘지 않습니다. Gen2에서 `target`
필드의 값이 21개인 joint 명령을 넘기면 예외 message는 다음과 같습니다.

```text
[E109] cannot set command: target has 21 values, expected 16
```

길이가 맞아도 `target` 필드에 아래 값이 하나라도 있으면 `set_command()`는 예외 없이 명령 전체를 버리고 직전
명령을 유지합니다.

| 명령 | 버려지는 값 |
|---|---|
| 모든 명령 | NaN 또는 Inf |
| `ActuatorPositionCommand` | `int32` 범위 밖 |

버릴 때마다 `Diagnostics`의 `rejected_command_count` 필드가 1 늘고, 거부가 시작될 때 warning log가 한 번
남습니다. 유효한 명령을 받은 뒤 다시 거부되면 warning log가 다시 남습니다.
