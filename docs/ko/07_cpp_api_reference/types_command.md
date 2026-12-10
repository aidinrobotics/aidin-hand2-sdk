[← C++ API Reference](../07_cpp_api_reference.md) | [English](../../en/07_cpp_api_reference/types_command.md) | 한국어

# `types/command.hpp`

| 심볼 | 종류 | 설명 |
|---|---|---|
| [`CommandMode`](#commandmode-열거형) | 열거형 | 활성 controller |
| [`Idle`](#idle-구조체) | 구조체 | 모든 액추에이터의 effort를 `0`으로 |
| [`JointPositionCommand`](#jointpositioncommand-구조체) | 구조체 | 관절 위치 목표 |
| [`JointImpedanceCommand`](#jointimpedancecommand-구조체) | 구조체 | joint impedance 목표 |
| [`ActuatorPositionCommand`](#actuatorpositioncommand-구조체) | 구조체 | 액추에이터 위치 목표 |
| [`ActuatorEffortCommand`](#actuatoreffortcommand-구조체) | 구조체 | 액추에이터 effort 목표 |

이 문서의 열거형 값은 바뀌지 않으며, 추가되는 값은 다음 번호를 사용합니다.

---

## `CommandMode` 열거형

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

[`set_command()`](hand.md#handset_command) 인자 type과 1:1입니다. [`get_command_mode()`](hand.md#handget_command_mode) 함수가
반환하고, [`CommandedState::command_mode`](types_state.md#commandedstate-구조체) 필드에 저장됩니다.

---

## `Idle` 구조체

```cpp
struct Idle {};
```

모든 액추에이터에 effort `0`을 송신합니다. 액추에이터는 enable된 채 `Running` 상태가 유지됩니다. 제어를 끝내려면
[`Hand::stop()`](hand.md#handstop) 함수를 호출합니다.

---

## `JointPositionCommand` 구조체

### `JointPositionCommand::JointPositionCommand()`

```cpp
explicit JointPositionCommand(const HandDescription& description);
JointPositionCommand() = delete;
```

`target` 필드에 `description`의 `active_joint_count` 값만큼의 `0`으로 초기화한 명령을 만듭니다.

**Parameters**     ｜ `description`: 명령으로 제어할 로봇 핸드의 [`HandDescription`](types_description.md#handdescription-구조체)

### 멤버 변수

| 필드 | 타입 | 단위 | 설명 |
|---|---|---|---|
| `target` | `std::vector<double>` | rad | 능동 관절(active joint)별 위치 목표, 길이 [`active_joint_count`](types_description.md#handdescription-구조체) |

### `JointPositionCommand::clamp()`

```cpp
void clamp(const HandDescription& description, WorkspaceClamp mode = WorkspaceClamp::Nearest);
```

`target` 필드를 손가락별 동작 범위 안으로 투영합니다.

**Parameters**     ｜ `description`: 명령으로 제어할 로봇 핸드의 `HandDescription` · `mode`: 범위 밖 값을 옮기는 방식([`WorkspaceClamp`](types_config.md#workspaceclamp-열거형))<br>
**Throws**         ｜ E109(`target` 길이가 `active_joint_count`와 다름). 예외를 던지면 `target` 필드에 값을 쓰지 않습니다<br>
**Notes**          ｜ [`set_command()`](hand.md#handset_command) 함수는
[`get_workspace_clamp()`](hand.md#handget_workspace_clamp) 함수가 반환하는 방식으로 같은 투영을 합니다. 그 값을 `mode`
인자로 전달하면 결과가 같습니다. 범위 모델은
[관절 동작 범위](../12_workspace_limits.md)에 있습니다

---

## `JointImpedanceCommand` 구조체

### `JointImpedanceCommand::JointImpedanceCommand()`

```cpp
explicit JointImpedanceCommand(const HandDescription& description);
JointImpedanceCommand() = delete;
```

`target` 필드에 `description`의 `active_joint_count` 값만큼의 `0`으로 초기화한 명령을 만듭니다.

**Parameters**     ｜ `description`: 명령으로 제어할 로봇 핸드의 [`HandDescription`](types_description.md#handdescription-구조체)

### 멤버 변수

| 필드 | 타입 | 단위 | 설명 |
|---|---|---|---|
| `target` | `std::vector<double>` | rad | 능동 관절(active joint)별 위치 목표, 길이 [`active_joint_count`](types_description.md#handdescription-구조체) |

송신하는 effort의 크기는 `max_effort` 값까지만 나갑니다.

gain은 명령이 아니라 [`JointImpedanceConfig`](types_config.md#jointimpedanceconfig-구조체) 구조체에 있고
[`set_controller_config()`](hand.md#handset_controller_config) 함수로 설정합니다.

### `JointImpedanceCommand::clamp()`

```cpp
void clamp(const HandDescription& description, WorkspaceClamp mode = WorkspaceClamp::Nearest);
```

[`JointPositionCommand::clamp()`](#jointpositioncommandclamp) 함수와 같습니다.

---

## `ActuatorPositionCommand` 구조체

### `ActuatorPositionCommand::ActuatorPositionCommand()`

```cpp
explicit ActuatorPositionCommand(const HandDescription& description);
ActuatorPositionCommand() = delete;
```

`target` 필드에 `description`의 `actuator_count` 값만큼의 `0`으로 초기화한 명령을 만듭니다.

**Parameters**     ｜ `description`: 명령으로 제어할 로봇 핸드의 [`HandDescription`](types_description.md#handdescription-구조체)

### 멤버 변수

| 필드 | 타입 | 단위 | 설명 |
|---|---|---|---|
| `target` | `std::vector<double>` | 엔코더 카운트 | 액추에이터별 위치 목표, 길이 [`actuator_count`](types_description.md#handdescription-구조체) |

`1000`보다 작은 값은 `1000`으로 송신됩니다.

---

## `ActuatorEffortCommand` 구조체

### `ActuatorEffortCommand::ActuatorEffortCommand()`

```cpp
explicit ActuatorEffortCommand(const HandDescription& description);
ActuatorEffortCommand() = delete;
```

`target` 필드에 `description`의 `actuator_count` 값만큼의 `0`으로 초기화한 명령을 만듭니다.

**Parameters**     ｜ `description`: 명령으로 제어할 로봇 핸드의 [`HandDescription`](types_description.md#handdescription-구조체)

### 멤버 변수

| 필드 | 타입 | 단위 | 설명 |
|---|---|---|---|
| `target` | `std::vector<double>` | 정격 전류의 0.1% | 액추에이터별 effort 목표, 길이 [`actuator_count`](types_description.md#handdescription-구조체) |

부호가 방향이고, 크기는 `max_effort` 값까지만 나갑니다. 정격 전류는 400 mA입니다.

---

## 검사

[`set_command()`](hand.md#handset_command)는 `target` 필드의 원소 중 아래 표의 값이 있으면 명령을 거부하고
`false`를 반환하며, 직전 명령을 유지합니다. 거부할 때마다
[`Diagnostics`](types_diagnostics.md#diagnostics-구조체) 구조체의 `rejected_command_count` 필드가 1 증가합니다.

| 명령 | 거부되는 값 |
|---|---|
| 모든 명령 | NaN 또는 Inf |
| `ActuatorPositionCommand` | `int32` 범위 밖 |
