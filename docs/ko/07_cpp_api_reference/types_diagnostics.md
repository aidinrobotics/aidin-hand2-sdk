[← C++ API Reference](../07_cpp_api_reference.md) | [English](../../en/07_cpp_api_reference/types_diagnostics.md) | 한국어

# `types/diagnostics.hpp`

| 심볼 | 종류 | 설명 |
|---|---|---|
| [`Alert`](#enum-alert) | enum | 진단 전체를 요약한 값 하나 |
| [`ActuatorErrorCode`](#enum-actuatorerrorcode) | enum | actuator가 보고한 오류 코드 |
| [`ActuatorIssue`](#enum-actuatorissue) | enum | SDK가 actuator에 대해 기록한 문제 |
| [`ActuatorHealth`](#actuatorhealth) | struct | actuator 하나의 enable·issue·오류 코드 |
| [`LoopHealth`](#loophealth) | struct | 제어·통신 루프의 주기와 계산 시간 |
| [`Diagnostics`](#diagnostics) | struct | [`get_diagnostics()`](hand.md#handget_diagnostics)가 채우는 값 |

이 문서의 enum 값은 바뀌지 않으며, 추가되는 값은 다음 번호를 사용합니다. 각 enum의 `to_string()`은 SDK가
log에 쓰는 이름을 반환하고, 범위 밖의 값이면 `"Unknown"`을 반환합니다.

---

## enum `Alert`

```cpp
enum class Alert : std::uint8_t {
  None  = 0,
  Warn  = 1,
  Error = 2,
};

constexpr const char* to_string(Alert alert) noexcept;
```

SDK가 `Diagnostics`의 `alert` 필드를 뺀 나머지 필드로 계산한 요약입니다. `Disconnected` 상태에서는 언제나 `None`입니다.

| 값 | 조건 |
|---|---|
| `Error` | `Faulted`, actuator 프레임이 끊김, `issue`가 기록된 actuator가 있음, `Running`에서 enable이 풀린 actuator가 있음 |
| `Warn` | `issue` 없이 오류 코드만 보고한 actuator가 있음, tactile 프레임이 끊김, `loop_health.period_ms`가 3 ms 이상 |
| `None` | 위 조건이 하나도 없음 |

SDK는 [`ConnectionMode`](types_config.md#enum-connectionmode)가 사용하지 않는 프레임과 actuator를 `alert` 계산에서
제외합니다. SDK는 연결 뒤 1초가 지나도 한 번도 오지 않은 프레임을 끊긴 것으로 판정합니다.

---

## enum `ActuatorErrorCode`

```cpp
enum class ActuatorErrorCode : std::uint16_t {
  None                     = 0x0000,
  OverCurrentError         = 0x2310,
  OverVoltageError         = 0x3210,
  UnderVoltageError        = 0x3220,
  OverTemperatureError     = 0x4210,
  CurrentDetectionError    = 0x5210,
  SpeedError               = 0x7310,
  CommunicationError       = 0x7500,
  FollowingError           = 0x8611,
  HallSensorError          = 0xFF01,
  OverLoadError            = 0xFF02,
  PositiveLimitSwitchError = 0xFF03,
  NegativeLimitSwitchError = 0xFF04,
  EmergencySwitchError     = 0xFF05,
  Sto1Error                = 0xFF06,
  Sto2Error                = 0xFF07,
  SerialEncoderChannelAError             = 0xFF24,
  SerialEncoderChannelADisconnectedError = 0xFF25,
  SerialEncoderChannelBError             = 0xFF26,
  SerialEncoderChannelBDisconnectedError = 0xFF27,
};

constexpr const char* to_string(ActuatorErrorCode code) noexcept;
```

actuator가 스스로 보고하는 오류 코드입니다. 오류를 보고한 actuator에 대한 SDK의 동작은
[6.8.1 Actuator 오류](../06_cpp_usage_guide.md#81-actuator-오류)에, 값과 코드는
[13.9.1 Actuator 오류 코드](../13_error_messages.md#91-actuator-오류-코드)에 있습니다.

---

## enum `ActuatorIssue`

```cpp
enum class ActuatorIssue : std::uint8_t {
  None                  = 0,
  NoResponse            = 1,
  EnableTimeout         = 2,
  ErrorLimitReached     = 3,
  StopUnconfirmed       = 4,
  HomingEnableTimeout   = 5,
  HomingDisableTimeout  = 6,
  HomingReEnableTimeout = 7,
  HomingSetHomeError    = 8,
  HomingSetHomeTimeout  = 9,
  ErrorClearFailed      = 10,
};

constexpr const char* to_string(ActuatorIssue issue) noexcept;
```

SDK가 그 actuator에 대해 기록한 문제입니다. 값마다 기록되는 때와 지워지는 때는
[13.9.2 Actuator issue](../13_error_messages.md#92-actuator-issue)에 있습니다.

---

## `ActuatorHealth`

| 필드 | 타입 | 설명 |
|---|---|---|
| `enabled` | `bool` | actuator가 Operation Enabled 상태인지. `Running`이 아니면 `false`가 정상 |
| `issue` | [`ActuatorIssue`](#enum-actuatorissue) | SDK가 기록한 문제 |
| `actuator_error_code` | [`ActuatorErrorCode`](#enum-actuatorerrorcode) | actuator가 지금 보고하는 오류 |

[`HandConfig`](types_config.md#handconfig)의 `disabled_actuators` 필드에 넣은 actuator는 모든 필드가 기본값
(`false`, `None`, `None`)입니다.

---

## `LoopHealth`

| 필드 | 타입 | 기대 값 | 설명 |
|---|---|---|---|
| `cycles` | `std::uint64_t` | 계속 증가 | 제어·통신 루프의 누적 cycle |
| `deadline_misses` | `std::uint64_t` | 늘지 않음 | 계산 시간이 주기(2 ms)를 넘긴 cycle 누적 |
| `period_ms` | `double` | `2.0` 근처 | 최근 1초 동안 cycle 시작 사이의 평균 간격(ms) |
| `compute_ms` | `double` | `2.0`보다 작음 | 마지막 cycle의 계산 시간(ms) |

---

## `Diagnostics`

| 필드 | 타입 | 기대 값 | 설명 |
|---|---|---|---|
| `alert` | [`Alert`](#enum-alert) | `None` | 아래 필드 전체의 요약 |
| `lifecycle` | [`HandLifecycle`](types_state.md#enum-handlifecycle) | `Running` | [`Hand`](hand.md#hand)가 도달한 것으로 관측된 상태 |
| `homing_state` | [`HomingState`](types_state.md#enum-homingstate) | `Succeeded` | 원점 상태 |
| `error_code` | `std::uint16_t` | `0` | `lifecycle` 값을 `Faulted`로 만든 사건의 [오류 번호](../13_error_messages.md#13-faulted에서-거부된-호출). `Faulted`가 아니면 `0` |
| `actuator_health` | `std::vector<ActuatorHealth>` | `issue`·오류 없음 | actuator별 상태, 길이 [`actuator_count`](types_description.md#handdescription). [`ActuatorHealth`](#actuatorhealth) |
| `link_health` | `std::vector<float>` | actuator 프레임 2 ms, tactile 프레임 10 ms 근처 | CAN 프레임별 수신 간격(ms), `frame_names` 순서 |
| `loop_health` | [`LoopHealth`](#loophealth) | `period_ms` 2 ms 근처 | 제어·통신 루프의 주기와 계산 시간 |
| `rejected_command_count` | `std::uint64_t` | 늘지 않음 | [검사](types_command.md#검사)에서 거부된 명령 수 |

`Faulted` 상태에서는 필드가 제어·통신 루프가 멈춘 때의 값으로 고정되고, `error_code` 필드가 그 원인을 담습니다. [`clear_fault()`](hand.md#handclear_fault)가 성공하면 `error_code`는
`0`이 되고, 실패하면 실패한 호출의 번호로 바뀝니다. `Disconnected`에서는 마지막으로 연결했을 때의 값이 남습니다.

`link_health` 필드의 값은 다음과 같습니다.

| 값 | 뜻 |
|---|---|
| `0` | 이번 연결에서 한 번도 오지 않음 |
| `-1` | 100 ms 동안 오지 않아 끊긴 것으로 봄 |
| 양수 | 최근 1초 평균 간격(ms) |

프레임이 끊겼을 때 SDK의 동작은 [6.8.2 통신 끊김](../06_cpp_usage_guide.md#82-통신-끊김)에 있습니다.

Gen2·Gen2B의 `frame_names` 필드에서 `position`·`velocity`·`current`·`status_word`는 actuator 프레임이고
나머지 8개는 tactile 프레임입니다. log와 오류 메시지는 프레임 이름 뒤에 메시지를 남긴 로봇 핸드의 CAN ID를
붙입니다(예: `palm2 (0x238)`).

---

### `Diagnostics::Diagnostics()`

```cpp
Diagnostics() = default;
explicit Diagnostics(const HandDescription& description);
```

`description` 인자를 받는 생성자는 `actuator_health` 필드를 길이 `actuator_count`로, `link_health` 필드를
`frame_names` 필드의 길이로 만듭니다.

**Parameters**     ｜ `description`: 진단을 읽을 로봇 핸드의 [`HandDescription`](types_description.md#handdescription)
