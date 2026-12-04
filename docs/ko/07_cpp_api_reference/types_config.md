[← C++ API Reference](../07_cpp_api_reference.md) | [English](../../en/07_cpp_api_reference/types_config.md) | 한국어

# `types/config.hpp`

| 심볼 | 종류 | 설명 |
|---|---|---|
| [`ConnectionMode`](#enum-connectionmode) | enum | SDK가 쓰는 CAN 프레임 |
| [`SafetyPolicy`](#enum-safetypolicy) | enum | actuator 오류와 tactile 프레임 끊김을 다루는 엄격도 |
| [`HandConfig`](#handconfig) | struct | [`create()`](hand_manager.md#handmanagercreate)에 넘기는 설정 |
| [`JointPositionConfig`](#jointpositionconfig) | struct | joint position controller의 filter 설정 |
| [`JointImpedanceConfig`](#jointimpedanceconfig) | struct | joint impedance controller의 gain 설정 |

---

## enum `ConnectionMode`

```cpp
enum class ConnectionMode {
  HandAndTactile = 0,
  HandOnly       = 1,
  TactileOnly    = 2,
};

constexpr const char* to_string(ConnectionMode mode) noexcept;
```

SDK가 쓰는 CAN 프레임을 정합니다. [`connect()`](hand.md#handconnect)가 언제 성공하는지, 통신이 언제 끊긴 것으로
보는지, `alert`가 무엇을 보는지가 이 값을 따릅니다. `to_string()`은 launch 인자와 설정 파일에 쓰는 소문자
이름(`"hand_and_tactile"`, `"hand_only"`, `"tactile_only"`)을 반환합니다.

| 값 | 쓰는 프레임 | 동작 |
|---|---|---|
| `HandAndTactile` | actuator 프레임 4개와 tactile 프레임 8개 | 기본값. tactile 프레임을 어떻게 다루는지는 `tactile_safety_policy`가 정함 |
| `HandOnly` | actuator 프레임 4개 | tactile 프레임을 기다리지도, 감시하지도 않음. tactile 센서가 없거나 끈 로봇 핸드에 씀 |
| `TactileOnly` | tactile 프레임 8개 | actuator를 제어하지 않음. tactile 프레임 하나만 와도 연결되고, 끊겨도 `Faulted`가 되지 않음. [`run()`](hand.md#handrun)·[`home()`](hand.md#handhome)은 E104로 거부 |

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

[`HandConfig`](#handconfig)의 `hand_safety_policy`·`tactile_safety_policy` 필드에 쓰이고, 기본값은 둘 다
`Safe`입니다. `to_string()`은 소문자 이름(`"loose_safe"`, `"safe"`, `"strict_safe"`)을 반환합니다.

`hand_safety_policy` 필드는 actuator 오류를 다룹니다.

| actuator 오류 | `LooseSafe` | `Safe` | `StrictSafe` |
|---|---|---|---|
| [`run()`](hand.md#handrun)·[`home()`](hand.md#handhome) 시작 때 있음 | 해제하고 진행 | 거부(E502) | 거부(E502) |
| 운전 중 3번째 | 계속 운전 | `Faulted`(E507) | `Faulted`(E507) |
| 운전 중 100 ms 안에 안 풀림 | 계속 운전 | `Faulted`(E506) | `Faulted`(E506) |
| [`clear_fault()`](hand.md#handclear_fault) 뒤 남음 | 성공 | 실패(E506) | 실패(E506) |

- `Safe`는 `UnderVoltageError`만 다르게 다룹니다. 시작 때 해제하고 진행하고, 세지 않고, 1000 ms까지 기다리고,
  `clear_fault()` 뒤 남아도 성공합니다.
- 오류 없이 enable이 풀린 것(`EnableLost`)도 오류로 셉니다. 횟수는 `Running` 상태에 들어갈 때마다 0부터 셉니다.

`tactile_safety_policy` 필드는 tactile 프레임 끊김을 다루고, `connection_mode`가 `HandAndTactile`일 때만
쓰입니다.

| tactile 프레임 | `LooseSafe` | `Safe` | `StrictSafe` |
|---|---|---|---|
| `connect()` | 기다리지 않음 | 8개를 기다림 | 8개를 기다림 |
| `run()`·`home()` 시작 때 끊겨 있음 | 진행 | 거부(E403) | 거부(E403) |
| 운전 중 끊김 | warning log | warning log | `Faulted`(E403) |

`LooseSafe`는 actuator 오류로 로봇 핸드를 멈추지 않으므로 개발과 하드웨어 점검에만 쓰십시오. `hand_safety_policy`가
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
| `rt_cpu_affinity` | `int` | `-1` | 제어·통신 루프를 실행하는 스레드를 고정할 CPU 번호. `-1`은 고정 안 함. 고정 결과는 연결할 때의 Connection Info log에 남음 |
| `disabled_actuators` | `std::vector<int>` | `{}` | 사용하지 않을 actuator 인덱스 |
| `connection_mode` | [`ConnectionMode`](#enum-connectionmode) | `HandAndTactile` | SDK가 쓰는 CAN 프레임 |
| `hand_safety_policy` | [`SafetyPolicy`](#enum-safetypolicy) | `Safe` | actuator 오류를 다루는 엄격도 |
| `tactile_safety_policy` | [`SafetyPolicy`](#enum-safetypolicy) | `Safe` | tactile 프레임 끊김을 다루는 엄격도 |

`disabled_actuators` 필드에 지정한 actuator는 shutdown 상태로 유지되어 전원이 인가되지 않고, homing과 오류
감시에서도 제외됩니다. 응답하지 않는 actuator가 있으면 homing이 실패하므로 그런 actuator는 이 필드에 넣으십시오.
자세한 동작은 [6.1.2 HandConfig](../06_cpp_usage_guide.md#12-handconfig)에 있습니다.

> [!NOTE]
> ROS 2 bringup은 자체 기본값을 씁니다. 위 SDK 기본값과 다를 수 있으므로 ROS 2 launch 문서를 함께
> 보십시오.

---

## `JointPositionConfig`

[`HandConfig`](#handconfig)와 별개이며 [`set_controller_config()`](hand.md#handset_controller_config)로만 넣습니다.
한 번도 넣지 않으면 아래 기본값이 쓰입니다.

| 필드 | 타입 | 기본값 | 설명 |
|---|---|---|---|
| `filter_enabled` | `bool` | `true` | deadband·저역통과 사용 여부. `false`면 둘 다 건너뜀 |
| `cutoff_freq` | `double` | `10.0` | 3차 저역통과의 section당 corner [Hz]. `0`이면 끔 |
| `deadband` | `double` | `0.000873` | 무시할 목표 변화의 크기 [rad]. `0`이면 끔 |

두 값을 고르는 기준은 [6.4.2.1 Joint position controller](../06_cpp_usage_guide.md#421-joint-position-controller)에 있습니다.
둘 중 하나라도 non-finite이거나 음수면 [`set_controller_config()`](hand.md#handset_controller_config)가 E106을
던집니다. 지금 값은 [`get_joint_position_config()`](hand.md#handget_joint_position_config)로 읽습니다.

---

## `JointImpedanceConfig`

[`set_controller_config()`](hand.md#handset_controller_config)로만 넣고, 한 번도 넣지 않으면 아래 기본값이
쓰입니다. 보통은 [`get_joint_impedance_config()`](hand.md#handget_joint_impedance_config)로 지금 값을 읽어 필드를
고친 뒤 넣습니다.

| 필드 | 타입 | 기본값 | 설명 |
|---|---|---|---|
| `stiffness` | `std::vector<double>` | 모두 `0.8` | active joint별 stiffness, [`active_joint_count`](types_description.md#handdescription)개. 0~1, 1 = joint의 hard stiffness |
| `filter_enabled` | `bool` | `true` | 목표 low-pass filter 사용 여부 |
| `cutoff_freq` | `double` | `10.0` | 목표 low-pass filter의 차단 주파수 [Hz] |

`stiffness` 필드의 순서는 [`JointImpedanceCommand::target`](types_command.md#jointimpedancecommand)과 같습니다.
`set_controller_config()`는 `stiffness` 필드의 길이가 `active_joint_count` 값과 다르면 E109, `stiffness` 필드에
non-finite이거나 0~1 밖의 값이 있으면 E107, `cutoff_freq` 필드가 non-finite이거나 음수면 E108을 던지고 기존 설정을
유지합니다.
Gen2에서 `stiffness` 필드가 비어 있으면 E109의 예외 message는 다음과 같습니다.

```text
[E109] cannot set controller config: stiffness has 0 values, expected 16
```

---

### `JointImpedanceConfig::JointImpedanceConfig()`

```cpp
explicit JointImpedanceConfig(const HandDescription& description);
JointImpedanceConfig() = delete;
```

`description` 모델의 기본값으로 설정을 만듭니다. `stiffness` 필드는 `active_joint_count`개의 `0.8`이고, 나머지
필드는 위 표의 기본값입니다.

**Parameters**     ｜ `description`: 설정을 넣을 로봇 핸드의 [`HandDescription`](types_description.md#handdescription)<br>
**Notes**          ｜ 기본 생성자는 없으므로 지금 값에서 시작하면
`JointImpedanceConfig config = hand.get_joint_impedance_config();`, 기본값에서 시작하면
`JointImpedanceConfig config(hand.get_description());`처럼 만드십시오
