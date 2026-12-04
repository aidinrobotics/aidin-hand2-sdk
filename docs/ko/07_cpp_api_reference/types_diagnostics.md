[← C++ API Reference](../07_cpp_api_reference.md) | [English](../../en/07_cpp_api_reference/types_diagnostics.md) | 한국어

# `types/diagnostics.hpp`

| 심볼 | 종류 | 설명 |
|---|---|---|
| [`Alert`](#enum-alert) | enum | 진단 전체를 요약한 값 하나 |
| [`ActuatorErrorCode`](#enum-actuatorerrorcode) | enum | actuator가 보고한 오류 코드 |
| [`ActuatorIssue`](#enum-actuatorissue) | enum | SDK가 actuator에 대해 기록한 문제 |
| [`ActuatorHealth`](#actuatorhealth) | struct | actuator 하나의 enable·issue·오류 코드 |
| [`LoopHealth`](#loophealth) | struct | 제어·통신 루프의 주기와 계산 시간 |
| [`Diagnostics`](#diagnostics) | struct | [`get_diagnostics()`](hand.md#handget_diagnostics)가 반환하는 값 |

이 문서의 enum 값은 바뀌지 않으며, 값이 추가되면 다음 번호를 씁니다. 각 enum의 `to_string()`은 log에
쓰는 이름을 반환하고, 범위 밖의 값이면 `"Unknown"`을 반환합니다.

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

SDK가 `Diagnostics`의 나머지 필드로 계산한 요약입니다. 화면 표시나 감시는 이 값 하나로 시작하고, 원인은
다른 필드에서 찾습니다. `Disconnected` 상태에서는 언제나 `None`입니다.

| 값 | 조건 |
|---|---|
| `Error` | `Faulted`, actuator 프레임이 끊김, `issue`가 기록된 actuator가 있음, `Running`에서 enable이 풀린 actuator가 있음 |
| `Warn` | `issue` 없이 오류 코드만 보고한 actuator가 있음, tactile 프레임이 끊김, `loop_health.period_ms`가 3 ms 이상 |
| `None` | 위 조건이 하나도 없음 |

[`ConnectionMode`](types_config.md#enum-connectionmode)가 읽지 않는 쪽의 프레임과 actuator는 보지 않습니다.
연결 뒤 1초가 지나도 한 번도 오지 않은 프레임은 끊긴 것으로 봅니다.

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

actuator가 스스로 보고하는 `0x603F` 오류 코드입니다. 오류를 보고한 actuator는 명령 적용 대상에서 제외되고,
제어·통신 루프가 그 actuator에 오류 해제를 반복 시도합니다. 운전 중 오류를 어떻게 세고 언제 멈추는지는
[`SafetyPolicy`](types_config.md#enum-safetypolicy)가 정합니다. 값별 조치는
[13.9.1 Actuator 오류 코드](../13_error_messages.md#91-actuator-오류-코드)에 있습니다.

---

## enum `ActuatorIssue`

```cpp
enum class ActuatorIssue : std::uint8_t {
  None                  = 0,
  NoResponse            = 1,   // 연결 뒤 데이터를 한 번도 보내지 않음 (E501)
  EnableTimeout         = 2,   // run()이 4 s 안에 enable시키지 못함 (E503)
  ErrorLimitReached     = 3,   // 운전 중 오류 횟수가 safety policy 한도에 닿음 (E507)
  StopUnconfirmed       = 4,   // quick stop을 확인해 주지 않음 (E402, E505)
  HomingEnableTimeout   = 5,   // homing 1~3단계가 제한 시간 안에 끝나지 않음 (E504)
  HomingDisableTimeout  = 6,
  HomingReEnableTimeout = 7,
  HomingSetHomeError    = 8,   // homing 6단계에서 homing 오류를 보고함 (E504)
  HomingSetHomeTimeout  = 9,   // homing 6단계가 제한 시간 안에 끝나지 않음 (E504)
  ErrorClearFailed      = 10,  // 운전 중 제한 시간 안에, 또는 clear_fault()가 오류를 해제하지 못함 (E506)
};

constexpr const char* to_string(ActuatorIssue issue) noexcept;
```

SDK가 그 actuator에 대해 기록한 문제입니다. [`connect()`](hand.md#handconnect)·[`run()`](hand.md#handrun)·
[`home()`](hand.md#handhome)·[`clear_fault()`](hand.md#handclear_fault)를 시작할 때 `None`으로 지워지고,
`NoResponse`는 그 상태가 계속되는 동안 남습니다. 기록되는 때는
[13.9.2 Actuator issue](../13_error_messages.md#92-actuator-issue)에 있습니다.

---

## `ActuatorHealth`

| 필드 | 타입 | 설명 |
|---|---|---|
| `enabled` | `bool` | actuator가 Operation Enabled 상태인지. `Running`이 아니면 `false`가 정상 |
| `issue` | [`ActuatorIssue`](#enum-actuatorissue) | SDK가 기록한 문제 |
| `actuator_error_code` | [`ActuatorErrorCode`](#enum-actuatorerrorcode) | actuator가 지금 보고하는 오류 |

[`HandConfig`](types_config.md#handconfig)의 `disabled_actuators` 필드에 넣은 actuator는 모든 필드가 기본값
(`false`, `None`, `None`)입니다. `issue`가 `None`이고 `actuator_error_code`만 있으면 SDK가 아직 문제로 기록하지
않은, 지켜볼 상태입니다.

---

## `LoopHealth`

| 필드 | 타입 | 기대 값 | 설명 |
|---|---|---|---|
| `cycles` | `std::uint64_t` | 계속 증가 | 제어·통신 루프의 누적 cycle |
| `deadline_misses` | `std::uint64_t` | 늘지 않음 | 계산 시간이 주기(2 ms)를 넘긴 cycle 누적 |
| `period_ms` | `double` | `2.0` 근처 | 최근 1초 동안 cycle 시작 사이의 평균 간격(ms) |
| `compute_ms` | `double` | `period_ms` 값보다 작음 | 마지막 cycle의 계산 시간(ms) |

`period_ms`가 3 ms 이상이면 `alert`가 `Warn`이 되고, 그렇게 바뀔 때 warning log가 한 번 남습니다.

---

## `Diagnostics`

| 필드 | 타입 | 기대 값 | 설명 |
|---|---|---|---|
| `alert` | [`Alert`](#enum-alert) | `None` | 아래 필드 전체의 요약 |
| `lifecycle` | [`HandLifecycle`](types_state.md#enum-handlifecycle) | `Running` | [`Hand`](hand.md#hand)가 도달한 것으로 관측된 상태 |
| `homing_state` | [`HomingState`](types_state.md#enum-homingstate) | `Succeeded` | 원점 상태 |
| `error_code` | `std::uint16_t` | `0` | `lifecycle` 값을 `Faulted`로 만든 사건의 [오류 번호](../13_error_messages.md#13-faulted에서-거부된-호출). `Faulted`가 아니면 `0` |
| `actuator_health` | `std::vector<ActuatorHealth>` | `issue`·오류 없음 | actuator별 상태, [`actuator_count`](types_description.md#handdescription)개. [`ActuatorHealth`](#actuatorhealth) |
| `link_health` | `std::vector<float>` | actuator 프레임 2 ms, tactile 프레임 10 ms 근처 | CAN 프레임별 수신 간격(ms), `frame_names` 순서 |
| `loop_health` | [`LoopHealth`](#loophealth) | `period_ms` 2 ms 근처 | 제어·통신 루프의 주기와 계산 시간 |
| `rejected_command_count` | `std::uint64_t` | 늘지 않음 | [검사](types_command.md#검사)에서 거부된 명령 수 |

`lifecycle` 필드는 요청이 아니라 관측 결과입니다. `Faulted`에서는 제어·통신 루프가 멈춘 때의 값으로 고정되고,
`error_code` 필드가 그 원인을 담습니다. [`clear_fault()`](hand.md#handclear_fault)가 성공하면 `error_code`는
`0`이 되고, 실패하면 실패한 호출의 번호로 바뀝니다. `Disconnected`에서는 마지막으로 연결했을 때의 값이 남습니다.

`link_health` 필드는 [`HandDescription`](types_description.md#handdescription)의 `frame_names` 필드와 같은 순서로,
CAN 프레임마다 최근 1초 동안 들어온 평균 간격(ms)을 담습니다. 정상이면 actuator 프레임은 2 ms, tactile 프레임은
10 ms 근처입니다.

| 값 | 뜻 |
|---|---|
| `0` | 이번 연결에서 한 번도 오지 않음 |
| `-1` | 100 ms 동안 오지 않아 끊긴 것으로 봄 |
| 양수 | 최근 1초 평균 간격(ms) |

Gen2·Gen2B의 `frame_names` 필드는 다음 순서입니다.

| 인덱스 | `frame_names` | 프레임 |
|---|---|---|
| 0~3 | `position` · `velocity` · `current` · `status_word` | actuator 프레임 4개 |
| 4~8 | `thumb` · `index` · `middle` · `ring` · `baby` | finger tactile 프레임 5개 |
| 9~11 | `palm1_upper` · `palm1_lower` · `palm2` | palm tactile 프레임 3개 |

다음은 프레임 이름과 수신 간격을 함께 출력하는 예입니다.

```cpp
const ah2::HandDescription& description = hand.get_description();
const ah2::Diagnostics diagnostics = hand.get_diagnostics();
for (std::size_t i = 0; i < description.frame_names.size(); ++i) {
  std::printf("%s %.2f ms\n", description.frame_names[i].c_str(), diagnostics.link_health[i]);
}
```

오류 message와 예외 이력은 들어 있지 않습니다. 원인을 볼 때는 log와 애플리케이션 쪽 예외 기록을 함께 보십시오.
`Faulted` 상태가 된 순간의 `Diagnostics`는 log에도 표로 남습니다([8.5 Log 기록](../08_cpp_logging.md#5-log-기록)).

---

### `Diagnostics::Diagnostics()`

```cpp
Diagnostics() = default;
explicit Diagnostics(const HandDescription& description);
```

`description`을 받는 생성자는 `actuator_health` 필드를 `actuator_count`개, `link_health` 필드를 `frame_names`
필드의 길이만큼 만듭니다. 이렇게 만든 값을 [`get_diagnostics()`](hand.md#handget_diagnostics)의 `out` 인자로
넘기면 첫 호출부터 메모리를 할당하지 않습니다.

**Parameters**     ｜ `description`: 진단을 읽을 로봇 핸드의 [`HandDescription`](types_description.md#handdescription)<br>
**Notes**          ｜ 기본 생성자로 만든 값도 `get_diagnostics()`에 넘길 수 있고, 첫 호출이 배열 길이를 맞춥니다
