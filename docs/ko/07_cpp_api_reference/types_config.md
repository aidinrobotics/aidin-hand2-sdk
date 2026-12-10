[← C++ API Reference](../07_cpp_api_reference.md) | [English](../../en/07_cpp_api_reference/types_config.md) | 한국어

# `types/config.hpp`

| 심볼 | 종류 | 설명 |
|---|---|---|
| [`ConnectionMode`](#enum-connectionmode) | enum | SDK가 사용하는 CAN 프레임 |
| [`SafetyPolicy`](#enum-safetypolicy) | enum | actuator 오류와 tactile 프레임 끊김에 적용하는 안전 정책 |
| [`HandConfig`](#handconfig) | struct | [`create()`](hand_manager.md#handmanagercreate)에 넘기는 설정 |
| [`JointPositionConfig`](#jointpositionconfig) | struct | joint position controller의 filter 설정 |
| [`JointImpedanceConfig`](#jointimpedanceconfig) | struct | joint impedance controller의 gain 설정 |

---

## enum `ConnectionMode`

```cpp
enum class ConnectionMode {
  TactileIncluded = 0,
  TactileExcluded = 1,
  TactileOnly     = 2,
};

constexpr const char* to_string(ConnectionMode mode) noexcept;
```

SDK가 사용하는 CAN 프레임을 정합니다. `to_string()`은 소문자 이름(`"tactile_included"`, `"tactile_excluded"`,
`"tactile_only"`)을 반환합니다.

| 값 | 사용하는 프레임 | 동작 |
|---|---|---|
| `TactileIncluded` | actuator 프레임 4개와 tactile 프레임 8개 | 기본값 |
| `TactileExcluded` | actuator 프레임 4개 | tactile 프레임을 기다리지도 감시하지도 않음 |
| `TactileOnly` | tactile 프레임 8개 | actuator를 제어하지 않음. tactile 프레임 하나만 와도 연결되고, 끊겨도 `Faulted`가 되지 않음. [`run()`](hand.md#handrun)·[`home()`](hand.md#handhome)은 거부 |

---

## enum `SafetyPolicy`

```cpp
enum class SafetyPolicy {
  LooseSafe  = 0,
  Safe       = 1,
  StrictSafe = 2,
};

constexpr const char* to_string(SafetyPolicy policy) noexcept;
```

[`HandConfig`](#handconfig)의 `actuator_safety_policy`·`tactile_safety_policy` 필드에 쓰이고, 기본값은 둘 다
`Safe`입니다. `to_string()`은 소문자 이름(`"loose_safe"`, `"safe"`, `"strict_safe"`)을 반환합니다.

- `actuator_safety_policy` 필드: actuator 오류가 생겼을 때 SDK가 로봇 핸드를 멈출지 정합니다.

  | 상황 | `LooseSafe` | `Safe` | `StrictSafe` |
  |---|---|---|---|
  | [`run()`](hand.md#handrun)·[`home()`](hand.md#handhome) 호출 때 actuator 오류 있음 | 진행 | 거부 | 거부 |
  | `Running` 중 actuator 오류 3번째 발생 | 계속 운전 | `Faulted` | `Faulted` |
  | `Running` 중 actuator 오류 100 ms 안에 해제 실패 | 계속 운전 | `Faulted` | `Faulted` |

  `Safe`는 `UnderVoltageError`를 `LooseSafe`와 같이 처리하되, 1000 ms 안에 해제되지 않으면 `Faulted` 상태가 됩니다.

- `tactile_safety_policy` 필드: tactile 프레임이 끊겼을 때 SDK가 로봇 핸드를 멈출지 정합니다. `connection_mode`가
  `TactileIncluded`일 때만 적용됩니다.

  | 상황 | `LooseSafe` | `Safe` | `StrictSafe` |
  |---|---|---|---|
  | `connect()` 호출 | 바로 연결 | tactile 프레임 8개를 기다림 | tactile 프레임 8개를 기다림 |
  | `run()`·`home()` 호출 때 tactile 프레임 끊김 | 진행 | 거부 | 거부 |
  | `Running` 중 tactile 프레임 끊김 | warning log | warning log | `Faulted` |

`LooseSafe`는 actuator 오류로 로봇 핸드를 멈추지 않으므로 개발과 하드웨어 점검에만 사용하십시오. `actuator_safety_policy`가
`LooseSafe`이면 연결할 때 warning log가 남습니다.

---

## `HandConfig`

### `HandConfig::HandConfig()`

```cpp
HandConfig(std::string interface_name, HandSide hand_side, HandModel hand_model);
```

**Parameters**     ｜ `interface_name`: CAN interface 이름 · `hand_side`: `Left` 또는 `Right` · `hand_model`: `Gen2` 또는 `Gen2B`<br>
**Throws**         ｜ E101 · E102 · E103: `interface_name` 필드가 비었거나 `hand_side`·`hand_model` 필드가 범위 밖일 때

---

### 멤버 변수

| 필드 | 타입 | 기본값 | 설명 |
|---|---|---|---|
| `interface_name` | `std::string` | 필수 | CAN interface 이름 |
| `hand_side` | [`HandSide`](types_description.md#enum-handside) | 필수 | 로봇 핸드 좌우 구분 |
| `hand_model` | [`HandModel`](types_description.md#enum-handmodel) | 필수 | 로봇 핸드 모델. [`HandDescription`](types_description.md#handdescription), kinematics, joint impedance의 hard stiffness가 이 값을 따릅니다 |
| `auto_home` | `bool` | `true` | [`run()`](hand.md#handrun)의 자동 homing 여부. `homing_state` 값이 `Succeeded`가 아닐 때만 수행 |
| `rt_cpu_affinity` | `int` | `-1` | 제어·통신 루프를 실행하는 스레드를 고정할 CPU 번호. `-1`이면 고정하지 않고 `connect()`를 호출한 스레드의 CPU 범위를 그대로 씀. 적용된 CPU는 Connection Info log의 `affinity` 행에 남고, 고정하지 못하면 warn log가 남음 |
| `disabled_actuators` | `std::vector<int>` | `{}` | 사용하지 않을 actuator 인덱스 |
| `connection_mode` | [`ConnectionMode`](#enum-connectionmode) | `TactileIncluded` | SDK가 사용하는 CAN 프레임 |
| `actuator_safety_policy` | [`SafetyPolicy`](#enum-safetypolicy) | `Safe` | actuator 오류에 적용하는 안전 정책 |
| `tactile_safety_policy` | [`SafetyPolicy`](#enum-safetypolicy) | `Safe` | tactile 프레임 끊김에 적용하는 안전 정책 |

`disabled_actuators` 필드에 지정한 actuator에는 전원이 인가되지 않고, homing과 오류 감시에서도 제외됩니다.
범위 밖 인덱스는 `create()`가 무시하고 warning log를 남깁니다.

---

## `JointPositionConfig`

[`HandConfig`](#handconfig)와 별개이며 [`set_controller_config()`](hand.md#handset_controller_config)로만 넣습니다.
한 번도 넣지 않으면 아래 기본값이 적용됩니다.

| 필드 | 타입 | 기본값 | 설명 |
|---|---|---|---|
| `filter_enabled` | `bool` | `true` | deadband·저역통과 사용 여부. `false`면 둘 다 건너뜀 |
| `cutoff_freq` | `double` | `10.0` | 3차 저역통과의 section당 corner [Hz]. `0`이면 끔 |
| `deadband` | `double` | `0.000873` | 무시할 목표 변화의 크기 [rad]. `0`이면 끔 |

`cutoff_freq`·`deadband` 값 중 하나라도 non-finite이거나 음수면 `set_controller_config()`가 거부하고 `false`를
반환합니다. 적용 중인 값은 [`get_joint_position_config()`](hand.md#handget_joint_position_config)로 읽습니다.

---

## `JointImpedanceConfig`

[`set_controller_config()`](hand.md#handset_controller_config)로만 넣고, 한 번도 넣지 않으면 아래 기본값이
적용됩니다.

| 필드 | 타입 | 기본값 | 설명 |
|---|---|---|---|
| `stiffness` | `std::vector<double>` | 모두 `0.8` | active joint별 stiffness, 길이 [`active_joint_count`](types_description.md#handdescription). 0~1, 1 = joint의 hard stiffness |
| `filter_enabled` | `bool` | `true` | 목표 low-pass filter 사용 여부 |
| `cutoff_freq` | `double` | `10.0` | 목표 low-pass filter의 차단 주파수 [Hz] |

`stiffness` 필드의 순서는 [`JointImpedanceCommand::target`](types_command.md#jointimpedancecommand)과 같습니다.
`stiffness` 필드의 길이가 `active_joint_count`와 다르거나, 값이 non-finite이거나 0~1 밖이거나, `cutoff_freq` 필드가
non-finite이거나 음수면 `set_controller_config()`가 거부하고 `false`를 반환합니다.

---

### `JointImpedanceConfig::JointImpedanceConfig()`

```cpp
explicit JointImpedanceConfig(const HandDescription& description);
JointImpedanceConfig() = delete;
```

`stiffness` 필드에 `description`의 `active_joint_count` 값만큼 `0.8`을 담은 설정을 만듭니다. 나머지 필드는 위 표의
기본값입니다.

**Parameters**     ｜ `description`: 설정을 넣을 로봇 핸드의 [`HandDescription`](types_description.md#handdescription)
