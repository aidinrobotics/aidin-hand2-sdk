[← C++ API Reference](../07_cpp_api_reference.md) | [English](../../en/07_cpp_api_reference/types_error.md) | 한국어

# `types/error.hpp`

| 심볼 | 종류 | 설명 |
|---|---|---|
| [`Exception`](#exception-클래스) | 클래스 | SDK 함수와 생성자가 호출에 실패하면 던지는 예외<br>`set_*()`·`reset_tactile_bias()` 함수 제외 |
| [`can_reconnect()`](#can_reconnect-함수) | 함수 | 같은 호출을 다시 시도해 복구할 수 있는 실패인지 판단 |
| [`error_code`](#error_code-네임스페이스) | 네임스페이스 | error code 상수 (`types/error_codes.hpp`) |

---

## `Exception` 클래스

SDK 함수와 생성자가 호출에 실패하면 던지는 예외이며, `std::runtime_error` 클래스를 상속합니다.
[`Hand`](hand.md#hand-클래스) 클래스의 `set_*()` 함수와 `reset_tactile_bias()` 함수는 요청을 거부하면 `false`를 반환하고,
SDK가 거부 사유를 log에 남깁니다.

### `Exception::Exception()`

```cpp
Exception(HandSide side, std::uint16_t code, std::string message);
Exception(std::uint16_t code, std::string message);
```

SDK가 예외 객체를 생성할 때 사용하는 생성자입니다.

- `side` 인자가 있는 생성자: 로봇 핸드 1대에 관한 실패. `what()` 함수가 `[left] [E<code>] <message>` 형식의 문자열을
  반환합니다
- `side` 인자가 없는 생성자: 로봇 핸드를 특정할 수 없거나 로봇 핸드 2대에 걸친 실패. `what()` 함수가
  `[E<code>] <message>` 형식의 문자열을 반환합니다

**Parameters**     ｜ `side`: 실패한 로봇 핸드 · `code`: error code · `message`: 실패 사유

---

### `Exception::code()`

```cpp
[[nodiscard]] std::uint16_t code() const noexcept;
```

**Returns**        ｜ error code (`E401`이면 `401`)<br>
**Notes**          ｜ error code의 백의 자리는 원인의 분류를 나타냅니다([13.1.2 Error code 범위](../13_error_messages.md#12-error-code-범위)).
비교할 때는 [`error_code`](#error_code-네임스페이스) 네임스페이스의 상수를 사용하십시오

---

## `can_reconnect()` 함수

```cpp
bool can_reconnect(std::uint16_t code) noexcept;
bool can_reconnect(const Exception& error) noexcept;
```

같은 호출을 다시 시도해 복구할 수 있는 실패인지 판단합니다. error code만으로 판단하고 상태를 변경하지
않습니다. 예외 객체를 인자로 전달하면 예외 객체의 [`code()`](#exceptioncode) 함수가 반환하는 error code로 판단합니다.

- `true`: 케이블, 전원, CAN interface 같은 통신 경로의 실패(E3xx·E401·E403·E404)
- `false`: 그 밖의 error code. 다시 시도해도 같은 원인으로 실패합니다
- `set_command()` 함수가 `false`를 반환하고 lifecycle이 `Faulted`인 경우:
  [`Diagnostics`](types_diagnostics.md#diagnostics-구조체) 구조체의 `error_code` 필드를 전달해
  `can_reconnect(diagnostics.error_code)`로 판단합니다

**Parameters**     ｜ `code`: error code · `error`: SDK가 던진 예외<br>
**Returns**        ｜ 다시 시도해 복구할 수 있는 실패이면 `true`

---

## `error_code` 네임스페이스

`types/error_codes.hpp` 파일에 있는 error code 상수입니다. [`code()`](#exceptioncode) 함수의 반환값이나
[`Diagnostics`](types_diagnostics.md#diagnostics-구조체) 구조체의 `error_code` 필드와 비교할 때 숫자 대신 사용합니다. 상수의
값은 바뀌지 않으며, 한 값을 다른 원인에 다시 사용하지 않습니다. error code별 오류 메시지와 조치는
[13. 오류 메시지와 조치](../13_error_messages.md)에 있습니다.

상수는 다음과 같습니다.

```cpp
namespace aidin_hand2::error_code {
// E1xx 인자와 설정
constexpr std::uint16_t kInterfaceNameEmpty          = 101;
constexpr std::uint16_t kHandSideInvalid             = 102;
constexpr std::uint16_t kHandModelInvalid            = 103;
constexpr std::uint16_t kTactileOnly                 = 104;
constexpr std::uint16_t kMaxEffortInvalid            = 105;
constexpr std::uint16_t kJointPositionConfigInvalid  = 106;
constexpr std::uint16_t kImpedanceStiffnessInvalid   = 107;
constexpr std::uint16_t kImpedanceCutoffInvalid      = 108;
constexpr std::uint16_t kArrayLengthInvalid          = 109;
constexpr std::uint16_t kTaxelIndexInvalid           = 110;
constexpr std::uint16_t kHandModelMismatch           = 111;
constexpr std::uint16_t kCommandValueInvalid         = 112;
constexpr std::uint16_t kWorkspaceClampInvalid       = 113;

// E2xx 호출 순서
constexpr std::uint16_t kAlreadyConnected            = 201;
constexpr std::uint16_t kNotConnected                = 202;
constexpr std::uint16_t kNotRunning                  = 204;
constexpr std::uint16_t kNotHomed                    = 205;
constexpr std::uint16_t kHandRunning                 = 206;
constexpr std::uint16_t kHandDestroyed               = 207;

// E3xx CAN 설정
constexpr std::uint16_t kInterfaceNotFound           = 301;
constexpr std::uint16_t kSocketPermissionDenied      = 302;
constexpr std::uint16_t kCanNotSupported             = 303;
constexpr std::uint16_t kCanFdNotConfigured          = 304;
constexpr std::uint16_t kInterfaceDown               = 305;
constexpr std::uint16_t kInterfaceOpenFailed         = 306;
constexpr std::uint16_t kOtherMaster                 = 307;

// E4xx 통신
constexpr std::uint16_t kNoFirstFrame                = 401;
constexpr std::uint16_t kStopUnconfirmed             = 402;
constexpr std::uint16_t kReceiveLost                 = 403;
constexpr std::uint16_t kTransmitFailed              = 404;

// E5xx 액추에이터
constexpr std::uint16_t kNoResponse                  = 501;
constexpr std::uint16_t kErrorReported               = 502;
constexpr std::uint16_t kEnableTimeout               = 503;
constexpr std::uint16_t kHomingFailed                = 504;
constexpr std::uint16_t kStopTimeout                 = 505;
constexpr std::uint16_t kErrorClearFailed            = 506;
constexpr std::uint16_t kErrorLimitReached           = 507;

// E6xx 제어·통신 루프
constexpr std::uint16_t kThreadStartFailed           = 601;
constexpr std::uint16_t kControlLoopTerminated       = 602;

// E9xx 예상하지 못한 오류
constexpr std::uint16_t kUnexpectedException         = 901;
constexpr std::uint16_t kInternalError               = 902;
}
```
