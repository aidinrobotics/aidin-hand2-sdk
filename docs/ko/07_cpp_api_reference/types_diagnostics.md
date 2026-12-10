[← C++ API Reference](../07_cpp_api_reference.md) | [English](../../en/07_cpp_api_reference/types_diagnostics.md) | 한국어

# `types/diagnostics.hpp`

| 심볼 | 종류 | 설명 |
|---|---|---|
| [`Alert`](#alert-열거형) | 열거형 | 진단 결과의 알림 수준 |
| [`ActuatorErrorCode`](#actuatorerrorcode-열거형) | 열거형 | 액추에이터가 보고한 error code |
| [`ActuatorIssue`](#actuatorissue-열거형) | 열거형 | SDK가 액추에이터별로 감지해 기록한 문제 |
| [`ActuatorHealth`](#actuatorhealth-구조체) | 구조체 | 액추에이터 하나의 enable 여부·issue·error code |
| [`LoopHealth`](#loophealth-구조체) | 구조체 | 제어·통신 루프의 주기와 처리 시간 |
| [`CommsStatus`](#commsstatus-열거형) | 열거형 | 데이터 종류 하나의 수신 또는 송신 상태 |
| [`CommsHealth`](#commshealth-구조체) | 구조체 | 데이터 종류별 수신·송신 상태와 주기 |
| [`Diagnostics`](#diagnostics-구조체) | 구조체 | [`get_diagnostics()`](hand.md#handget_diagnostics) 함수로 읽는 값 |

이 문서의 열거형 값은 바뀌지 않으며, 추가되는 값은 다음 번호를 사용합니다. 각 열거형의 `to_string()` 함수는 SDK
log에 나오는 값 이름을 반환하고, 범위 밖의 값이면 `"Unknown"`을 반환합니다.

---

## `Alert` 열거형

```cpp
enum class Alert : std::uint8_t {
  None  = 0,
  Warn  = 1,
  Error = 2,
};

constexpr const char* to_string(Alert alert) noexcept;
```

SDK가 `Diagnostics` 구조체의 다른 필드에서 감지한 문제의 알림 수준입니다. `lifecycle` 필드가 `Disconnected`이면 언제나
`None`입니다.

| 값 | 조건 |
|---|---|
| `Error` | `lifecycle`: `Faulted`<br>`transmit_status`: `Failed`<br>액추에이터 데이터의 `receive_status`: `Lost`·`Inactive`<br>`issue`: `None`이 아닌 액추에이터<br>`Running` 상태에서 `enabled`: `false`인 액추에이터 |
| `Warn` | `actuator_error_code`: `None`이 아닌 액추에이터<br>촉각 데이터의 `receive_status`: `Lost`·`Inactive`<br>`period_ms`: 3 ms 이상 |
| `None` | `Error`·`Warn` 조건에 하나도 해당하지 않는 경우 |

[`ConnectionMode`](types_config.md#connectionmode-열거형) 값이 `TactileOnly`이면 액추에이터 데이터와 액추에이터를,
`TactileExcluded`이면 촉각 데이터를 `alert` 계산에서 제외합니다. `receive_status` 필드 값 `Inactive`는 첫 데이터를 수신하고
1 s가 지난 뒤부터 조건에 해당합니다.

---

## `ActuatorErrorCode` 열거형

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

액추에이터가 스스로 보고하는 error code입니다. 오류를 보고한 액추에이터에 대한 SDK의 동작은
[6.8.5.2 오류를 보고한 액추에이터](../06_cpp_usage_guide.md#852-오류를-보고한-액추에이터)에, 값별 원인은
[13.9.1 액추에이터 error code](../13_error_messages.md#91-액추에이터-error-code)에 있습니다.

---

## `ActuatorIssue` 열거형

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

SDK가 액추에이터별로 감지해 기록한 문제입니다. 값마다 기록되는 조건과 지워지는 조건은
[13.9.2 액추에이터 issue](../13_error_messages.md#92-액추에이터-issue)에 있습니다.

---

## `ActuatorHealth` 구조체

| 필드 | 타입 | 정상 값 | 설명 |
|---|---|---|---|
| `enabled` | `bool` | `Running` 상태: `true`<br>그 밖의 상태: `false` | 액추에이터가 enable된 상태인지 여부 |
| `issue` | [`ActuatorIssue`](#actuatorissue-열거형) | `None` | SDK가 액추에이터별로 감지해 기록한 문제 |
| `actuator_error_code` | [`ActuatorErrorCode`](#actuatorerrorcode-열거형) | `None` | 액추에이터가 현재 보고하는 오류 |

[`HandConfig`](types_config.md#handconfig-구조체) 구조체의 `disabled_actuators` 필드에 지정한 액추에이터는 모든 필드가
기본값(`false`, `None`, `None`)입니다.

---

## `LoopHealth` 구조체

| 필드 | 타입 | 정상 값 | 설명 |
|---|---|---|---|
| `cycles` | `std::uint64_t` | 계속 증가하는 값 | 제어·통신 루프의 누적 실행 횟수 |
| `deadline_misses` | `std::uint64_t` | 증가하지 않는 값 | 제어·통신 루프 1회의 처리 시간이 제어·통신 주기(2 ms)를 초과한 횟수 |
| `period_ms` | `double` | 2 ms 근처 | 최근 1 s 동안 측정한 제어·통신 주기의 평균(ms) |
| `compute_ms` | `double` | 2 ms 미만 | 마지막으로 실행한 제어·통신 루프 1회의 처리 시간(ms) |

---

## `CommsStatus` 열거형

```cpp
enum class CommsStatus : std::uint8_t {
  Inactive = 0,
  Ok       = 1,
  Lost     = 2,
  Failed   = 3,
};

constexpr const char* to_string(CommsStatus status) noexcept;
```

| 값 | 수신 | 송신 |
|---|---|---|
| `Inactive` | 이번 연결에서 아직 한 번도 수신되지 않은 상태 | 명령을 송신하지 않는 상태<br>명령을 송신하는 때: `Running` 상태, `stop()`·`clear_fault()` 함수 실행 중 |
| `Ok` | 100 ms 안에 수신된 상태 | 100 ms 안에 송신된 상태 |
| `Lost` | 수신이 시작된 뒤 100 ms 넘게 수신되지 않은 상태 | - |
| `Failed` | - | 송신에 실패해 E404로 `Faulted` 상태가 된 상태 |

통신이 끊겼을 때 SDK의 동작은 [6.8.6.2 통신 끊김](../06_cpp_usage_guide.md#862-통신-끊김)에 있습니다.

---

## `CommsHealth` 구조체

| 필드 | 타입 | 정상 값 | 설명 |
|---|---|---|---|
| `receive_status` | [`std::vector<CommsStatus>`](#commsstatus-열거형) | `Ok` | 데이터 종류별 수신 상태<br>순서: [`receive_names`](types_description.md#handdescription-구조체) 필드 |
| `receive_interval_ms` | `std::vector<float>` | 액추에이터 데이터: 2 ms 근처<br>촉각 데이터: 10 ms 근처 | 데이터 종류별 수신 주기(ms)<br>순서: `receive_names` 필드 |
| `transmit_status` | [`std::vector<CommsStatus>`](#commsstatus-열거형) | `Running` 상태: `Ok` | 명령 송신 상태<br>순서: [`transmit_names`](types_description.md#handdescription-구조체) 필드 |
| `transmit_interval_ms` | `std::vector<float>` | `Running` 상태: 2 ms 근처 | 명령 송신 주기(ms)<br>순서: `transmit_names` 필드 |

주기 값은 상태가 `Ok`일 때만 숫자이고, 그 밖의 상태에서는 NaN입니다. 수신 주기는 커널이 프레임을 수신한 시각으로
계산하므로 제어·통신 루프의 주기와 무관합니다.

`receive_names` 필드에서 `position`·`velocity`·`current`·`status` 이름은 액추에이터 데이터이고 나머지 8개는 촉각 데이터입니다.
`transmit_names` 필드에는 `command` 1개가 있습니다. SDK는 log와 오류 메시지에서 데이터 종류 이름 뒤에 데이터 종류의
CAN ID를 붙입니다(예: `palm2 (0x238)`).

---

## `Diagnostics` 구조체

### `Diagnostics::Diagnostics()`

```cpp
Diagnostics() = default;
explicit Diagnostics(const HandDescription& description);
```

`description` 인자가 있는 생성자는 `actuator_health` 필드의 길이를 `actuator_count` 필드 값으로, `comms_health` 필드의
수신 배열 길이를 `receive_names` 필드의 길이로, 송신 배열 길이를 `transmit_names` 필드의 길이로 맞춥니다.

**Parameters**     ｜ `description`: 진단을 읽을 로봇 핸드의 [`HandDescription`](types_description.md#handdescription-구조체)

### 멤버 변수

| 필드 | 타입 | 정상 값 | 설명 |
|---|---|---|---|
| `alert` | [`Alert`](#alert-열거형) | `None` | 알림 수준 |
| `lifecycle` | [`HandLifecycle`](types_state.md#handlifecycle-열거형) | `Running` | 현재 lifecycle |
| `homing_state` | [`HomingState`](types_state.md#homingstate-열거형) | `Succeeded` | 호밍 진행 상황 |
| `error_code` | `std::uint16_t` | `0` | `Faulted` 상태로 전환한 원인의 [error code](../13_error_messages.md#13-faulted에서-거부된-호출)<br>`Faulted` 상태가 아니면 `0` |
| `actuator_health` | [`std::vector<ActuatorHealth>`](#actuatorhealth-구조체) | 모든 액추에이터의 `actuator_error_code`와 `issue` 필드가 `None` | 액추에이터별 상태<br>길이: [`actuator_count`](types_description.md#handdescription-구조체) |
| `comms_health` | [`CommsHealth`](#commshealth-구조체) | `receive_status`와 `transmit_status` 필드의 모든 값이 `Ok` | 데이터 종류별 수신·송신 상태와 주기 |
| `loop_health` | [`LoopHealth`](#loophealth-구조체) | `period_ms` 2 ms 근처 | 제어·통신 루프의 주기와 처리 시간 |
| `rejected_command_count` | `std::uint64_t` | 증가하지 않는 값 | [값 검사](types_command.md#검사)에서 거부된 명령의 누적 개수 |

`Faulted` 상태에서는 필드 값이 제어·통신 루프가 멈춘 때의 값으로 고정됩니다. `Faulted` 상태에서 호출한
[`clear_fault()`](hand.md#handclear_fault) 함수가 성공하면 `error_code` 필드 값은 `0`이 되고, 실패하면 실패의 error code로
바뀝니다. `Disconnected` 상태에서 `alert` 필드는 `None`이고 `error_code` 필드 값은 `0`이며, 나머지 필드에는
마지막으로 연결했을 때의 값이 남습니다.
