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
반환하고, [`CommandedState::command_mode`](types_state.md#commandedstate) 필드에 담깁니다. 번호는 바뀌지 않습니다.

---

## `Idle`

```cpp
struct Idle {};
```

모든 actuator에 effort `0`을 보냅니다. actuator는 enable된 채 `Running` 상태가 유지됩니다. 제어를 끝내려면
[`Hand::stop()`](hand.md#handstop)을 호출합니다.

---

## `JointPositionCommand`

| 필드 | 타입 | 단위 | 설명 |
|---|---|---|---|
| `target` | `std::vector<double>` | rad | active joint별 위치 목표, 길이 [`active_joint_count`](types_description.md#handdescription) |

---

### `JointPositionCommand::JointPositionCommand()`

```cpp
explicit JointPositionCommand(const HandDescription& description);
JointPositionCommand() = delete;
```

`target` 필드에 `description`의 `active_joint_count` 값만큼 `0`을 담은 명령을 만듭니다.

**Parameters**     ｜ `description`: 명령을 보낼 로봇 핸드의 [`HandDescription`](types_description.md#handdescription)

---

### `JointPositionCommand::clamp()`

```cpp
void clamp(const HandDescription& description);
```

`target` 필드를 finger별 동작 범위 안으로 투영합니다.

**Parameters**     ｜ `description`: 명령을 보낼 로봇 핸드의 `HandDescription`<br>
**Throws**         ｜ E109(`target` 길이가 `active_joint_count`와 다름). 이때 `target` 필드를 바꾸지 않습니다<br>
**Notes**          ｜ [`set_command()`](hand.md#handset_command)도 같은 투영을 합니다. 범위 모델은
[Joint 동작 범위](../12_workspace_limits.md)에 있습니다

---

## `JointImpedanceCommand`

| 필드 | 타입 | 단위 | 설명 |
|---|---|---|---|
| `target` | `std::vector<double>` | rad | active joint별 위치 목표, 길이 [`active_joint_count`](types_description.md#handdescription) |

gain은 명령이 아니라 [`JointImpedanceConfig`](types_config.md#jointimpedanceconfig)에 있고
[`set_controller_config()`](hand.md#handset_controller_config)로 정합니다.

---

### `JointImpedanceCommand::JointImpedanceCommand()`

```cpp
explicit JointImpedanceCommand(const HandDescription& description);
JointImpedanceCommand() = delete;
```

`target` 필드에 `description`의 `active_joint_count` 값만큼 `0`을 담은 명령을 만듭니다.

**Parameters**     ｜ `description`: 명령을 보낼 로봇 핸드의 [`HandDescription`](types_description.md#handdescription)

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
| `target` | `std::vector<double>` | encoder count | actuator별 위치 목표, 길이 [`actuator_count`](types_description.md#handdescription) |

`1000`보다 작은 값은 `1000`으로 보냅니다.

---

### `ActuatorPositionCommand::ActuatorPositionCommand()`

```cpp
explicit ActuatorPositionCommand(const HandDescription& description);
ActuatorPositionCommand() = delete;
```

`target` 필드에 `description`의 `actuator_count` 값만큼 `0`을 담은 명령을 만듭니다.

**Parameters**     ｜ `description`: 명령을 보낼 로봇 핸드의 [`HandDescription`](types_description.md#handdescription)

---

## `ActuatorEffortCommand`

| 필드 | 타입 | 단위 | 설명 |
|---|---|---|---|
| `target` | `std::vector<double>` | 정격 전류의 0.1% | actuator별 effort 목표, 길이 [`actuator_count`](types_description.md#handdescription) |

부호가 방향이고, 크기는 `max_effort` 값까지만 나갑니다. 정격 전류는
[`HandDescription`](types_description.md#handdescription)의 `rated_current_mA` 필드 값이고 Gen2·Gen2B에서는
400 mA입니다.

---

### `ActuatorEffortCommand::ActuatorEffortCommand()`

```cpp
explicit ActuatorEffortCommand(const HandDescription& description);
ActuatorEffortCommand() = delete;
```

`target` 필드에 `description`의 `actuator_count` 값만큼 `0`을 담은 명령을 만듭니다.

**Parameters**     ｜ `description`: 명령을 보낼 로봇 핸드의 [`HandDescription`](types_description.md#handdescription)

---

## 검사

[`set_command()`](hand.md#handset_command)는 `target` 필드에 아래 표의 값이 하나라도 있으면 명령 전체를 거부하고
`false`를 반환하며, 직전 명령을 유지합니다. 거부할 때마다
[`Diagnostics`](types_diagnostics.md#diagnostics)의 `rejected_command_count` 필드가 1 늘어납니다.

| 명령 | 거부되는 값 |
|---|---|
| 모든 명령 | NaN 또는 Inf |
| `ActuatorPositionCommand` | `int32` 범위 밖 |
