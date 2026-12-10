[← C++ API Reference](../07_cpp_api_reference.md) | [English](../../en/07_cpp_api_reference/types_config.md) | 한국어

# `types/config.hpp`

| 심볼 | 종류 | 설명 |
|---|---|---|
| [`ConnectionMode`](#connectionmode-열거형) | 열거형 | SDK가 수신하는 데이터의 종류 |
| [`SafetyPolicy`](#safetypolicy-열거형) | 열거형 | 액추에이터 오류와 촉각 데이터 수신 끊김에 적용하는 안전 정책 |
| [`WorkspaceClamp`](#workspaceclamp-열거형) | 열거형 | 동작 범위 밖 관절 명령을 동작 범위 안으로 투영하는 방식 |
| [`HandConfig`](#handconfig-구조체) | 구조체 | [`create()`](hand_manager.md#handmanagercreate) 함수에 전달하는 설정 |
| [`JointPositionConfig`](#jointpositionconfig-구조체) | 구조체 | joint position controller의 저역 통과 필터와 deadband 설정 |
| [`JointImpedanceConfig`](#jointimpedanceconfig-구조체) | 구조체 | joint impedance controller의 강성과 저역 통과 필터 설정 |

이 문서의 열거형 값은 바뀌지 않으며, 추가되는 값은 다음 번호를 사용합니다.

---

## `ConnectionMode` 열거형

```cpp
enum class ConnectionMode {
  TactileIncluded = 0,
  TactileExcluded = 1,
  TactileOnly     = 2,
};

constexpr const char* to_string(ConnectionMode mode) noexcept;
```

SDK가 수신하는 데이터의 종류입니다. `to_string()` 함수는 소문자 이름(`"tactile_included"`, `"tactile_excluded"`,
`"tactile_only"`)을 반환합니다.

| 값 | 수신하는 데이터 | 동작 |
|---|---|---|
| `TactileIncluded` | 액추에이터 데이터 4종과 촉각 데이터 8종 | 기본값 |
| `TactileExcluded` | 액추에이터 데이터 4종 | 촉각 데이터 대기와 감시 생략 |
| `TactileOnly` | 촉각 데이터 8종 | 액추에이터 제어 없이 촉각 데이터만 수신<br>연결 조건: 촉각 데이터 1종 이상 수신<br>촉각 데이터 수신 끊김: `Faulted` 상태 전환 조건에서 제외<br>[`run()`](hand.md#handrun)·[`home()`](hand.md#handhome) 함수: E104 예외 |

---

## `SafetyPolicy` 열거형

```cpp
enum class SafetyPolicy {
  LooseSafe  = 0,
  Safe       = 1,
  StrictSafe = 2,
};

constexpr const char* to_string(SafetyPolicy policy) noexcept;
```

[`HandConfig`](#handconfig-구조체) 구조체의 `actuator_safety_policy`·`tactile_safety_policy` 필드에 쓰이고, 기본값은 `actuator_safety_policy` 필드가
`Safe`, `tactile_safety_policy` 필드가 `LooseSafe`입니다. `to_string()` 함수는 소문자 이름(`"loose_safe"`, `"safe"`, `"strict_safe"`)을 반환합니다.

- `actuator_safety_policy` 필드: 액추에이터 오류가 있을 때 SDK는 다음과 같이 동작합니다.

  | 상황 | `LooseSafe` | `Safe` | `StrictSafe` |
  |---|---|---|---|
  | [`run()`](hand.md#handrun)·[`home()`](hand.md#handhome) 함수 호출 때 액추에이터 오류가 있는 경우 | 진행 | 예외 | 예외 |
  | `Running` 상태에서 액추에이터 오류 3번째 발생 | `Running` 상태 유지 | `Faulted` | `Faulted` |
  | `Running` 상태에서 액추에이터 오류 100 ms 안에 해제 실패 | `Running` 상태 유지 | `Faulted` | `Faulted` |

  `Safe` 값은 `UnderVoltageError` 오류를 `LooseSafe` 값과 같이 처리하고, `UnderVoltageError` 오류가 1 s 안에 해제되지 않으면
  `Faulted` 상태로 전환합니다.

- `tactile_safety_policy` 필드: 촉각 데이터 수신이 끊겼을 때 SDK는 다음과 같이 동작합니다. `connection_mode` 필드 값이
  `TactileIncluded`일 때만 적용됩니다.

  | 상황 | `LooseSafe` | `Safe` | `StrictSafe` |
  |---|---|---|---|
  | `connect()` 함수 호출 | 바로 연결 | 촉각 데이터 8종 수신까지 대기 | 촉각 데이터 8종 수신까지 대기 |
  | `run()`·`home()` 함수 호출 때 촉각 데이터의 `receive_status` 필드가 `Lost`인 경우 | 진행 | 예외 | 예외 |
  | `Running` 상태에서 촉각 데이터 수신이 끊긴 경우 | warning log | warning log | `Faulted` |

> [!WARNING]
> `actuator_safety_policy` 필드 값이 `LooseSafe`이면 액추에이터 오류가 반복되어도 로봇 핸드가 멈추지 않습니다. 개발과
> 하드웨어 점검에만 사용하십시오. 연결할 때 SDK가 warning log를 남깁니다.

---

## `WorkspaceClamp` 열거형

```cpp
enum class WorkspaceClamp {
  PreserveFlexion = 0,
  Nearest         = 1,
};

constexpr const char* to_string(WorkspaceClamp mode) noexcept;
```

[`Hand::set_workspace_clamp()`](hand.md#handset_workspace_clamp) 함수와
[`clamp()`](types_command.md#jointpositioncommandclamp) 함수의 `mode` 인자에 쓰이고, 기본값은 `Nearest`입니다.
`to_string()` 함수는 소문자 이름(`"preserve_flexion"`, `"nearest"`)을 반환합니다.

손가락마다 굴곡 관절과 외전 관절의 명령은 하나의 동작 범위를 공유합니다. 두 관절의 명령이 동작 범위 밖이면 SDK가
다음과 같이 동작 범위 안으로 투영합니다.

| 값 | 투영하는 점 | 굴곡 명령 |
|---|---|---|
| `Nearest` | 경계에서 가장 가까운 점 | 외전과 함께 변경 가능 |
| `PreserveFlexion` | 굴곡은 유지하고 외전만 경계값까지 줄인 점 | 굴곡 범위 안이면 유지 |

경계와 계산식은 [12. 관절 동작 범위](../12_workspace_limits.md)에 있습니다.

---

## `HandConfig` 구조체

### `HandConfig::HandConfig()`

```cpp
HandConfig(std::string interface_name, HandSide hand_side, HandModel hand_model);
```

**Parameters**     ｜ `interface_name`: CAN interface 이름 · `hand_side`: `Left` 또는 `Right` · `hand_model`: `Gen2` 또는 `Gen2B`<br>
**Throws**         ｜ E101(`interface_name`이 빈 문자열인 경우) · E102(`hand_side`가 범위 밖인 경우) · E103(`hand_model`이 범위 밖인 경우)

### 멤버 변수

| 필드 | 타입 | 기본값 | 설명 |
|---|---|---|---|
| `interface_name` | `std::string` | 필수 | CAN interface 이름 |
| `hand_side` | [`HandSide`](types_description.md#handside-열거형) | 필수 | 로봇 핸드 좌우 구분 |
| `hand_model` | [`HandModel`](types_description.md#handmodel-열거형) | 필수 | 로봇 핸드 모델<br>모델에 따라 다른 것: [`HandDescription`](types_description.md#handdescription-구조체) 구조체, kinematics, joint impedance의 최대 강성 |
| `auto_home` | `bool` | `true` | [`run()`](hand.md#handrun) 함수의 자동 호밍 여부. `homing_state` 필드 값이 `Succeeded`가 아닐 때만 수행 |
| `rt_cpu_affinity` | `int` | `-1` | 제어·통신 루프를 실행하는 스레드를 고정할 CPU 번호<br>`-1`: 고정 없이 `connect()` 함수를 호출한 스레드의 CPU 범위 사용<br>적용 결과: Connection Info log의 `affinity` 행<br>고정 실패: warning log |
| `disabled_actuators` | `std::vector<int>` | `{}` | 사용하지 않을 [액추에이터 인덱스](../01_specification.md#23-액추에이터) |
| `connection_mode` | [`ConnectionMode`](#connectionmode-열거형) | `TactileIncluded` | 로봇 핸드 연결 모드 |
| `actuator_safety_policy` | [`SafetyPolicy`](#safetypolicy-열거형) | `Safe` | 액추에이터 오류에 적용하는 안전 정책 |
| `tactile_safety_policy` | [`SafetyPolicy`](#safetypolicy-열거형) | `LooseSafe` | 촉각 데이터 수신 끊김에 적용하는 안전 정책 |

`disabled_actuators` 필드에 지정한 액추에이터에는 전원이 인가되지 않고, 호밍과 오류 감시에서도 제외됩니다.
`create()` 함수는 범위 밖 인덱스를 무시하고, SDK가 warning log를 남깁니다.

---

## `JointPositionConfig` 구조체

`JointPositionConfig` 구조체를 [`set_controller_config()`](hand.md#handset_controller_config) 함수에 전달해 설정합니다.
설정하기 전에는 joint position controller가 다음 표의 기본값으로 동작합니다.

| 필드 | 타입 | 기본값 | 설명 |
|---|---|---|---|
| `filter_enabled` | `bool` | `true` | 필터 사용 여부<br>`false`면 저역 통과 필터와 deadband를 모두 생략 |
| `cutoff_freq` | `double` | `10.0` | 저역 통과 필터의 차단 주파수 [Hz]<br>차단 주파수보다 높은 주파수 성분을 감쇠<br>`0`이면 생략 |
| `deadband` | `double` | `0.000873` | 명령 값을 적용하는 최소 변화폭 [rad]<br>직전에 적용한 값과의 차이가 최소 변화폭보다 작은 명령 값은 무시<br>`0`이면 생략 |

다음 경우에 `set_controller_config()` 함수는 요청을 거부하고 `false`를 반환합니다.

- `cutoff_freq`·`deadband` 필드 값이 NaN 또는 Inf이거나 음수인 경우

적용 중인 값은 [`get_joint_position_config()`](hand.md#handget_joint_position_config) 함수로 확인합니다.

---

## `JointImpedanceConfig` 구조체

`JointImpedanceConfig` 구조체를 [`set_controller_config()`](hand.md#handset_controller_config) 함수에 전달해 설정합니다.
설정하기 전에는 joint impedance controller가 아래 표의 기본값으로 동작합니다.

### `JointImpedanceConfig::JointImpedanceConfig()`

```cpp
explicit JointImpedanceConfig(const HandDescription& description);
JointImpedanceConfig() = delete;
```

`stiffness` 필드의 길이를 `description` 인자의 `active_joint_count` 필드 값으로 맞추고 모든 값을 `0.8`로 초기화합니다.
나머지 필드는 아래 표의 기본값으로 초기화합니다.

**Parameters**     ｜ `description`: 설정을 적용할 로봇 핸드의 [`HandDescription`](types_description.md#handdescription-구조체)

### 멤버 변수

| 필드 | 타입 | 기본값 | 설명 |
|---|---|---|---|
| `stiffness` | `std::vector<double>` | 모두 `0.8` | 능동 관절(active joint)마다의 강성<br>범위: 0~1 (`1`이 관절의 최대 강성)<br>길이: [`active_joint_count`](types_description.md#handdescription-구조체) |
| `filter_enabled` | `bool` | `true` | 필터 사용 여부<br>`false`면 저역 통과 필터를 생략 |
| `cutoff_freq` | `double` | `10.0` | 저역 통과 필터의 차단 주파수 [Hz]<br>차단 주파수보다 높은 주파수 성분을 감쇠<br>`0`이면 생략 |

`stiffness` 필드의 순서는 [`JointImpedanceCommand::target`](types_command.md#jointimpedancecommand-구조체) 필드와 같습니다.

다음 경우에 `set_controller_config()` 함수는 요청을 거부하고 `false`를 반환합니다.

- `stiffness` 필드의 길이가 `active_joint_count` 필드 값과 다른 경우
- `stiffness` 필드에 NaN 또는 Inf, 0~1 밖의 값이 있는 경우
- `cutoff_freq` 필드 값이 NaN 또는 Inf이거나 음수인 경우
