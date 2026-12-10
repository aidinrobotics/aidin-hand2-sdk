[← C++ API Reference](../07_cpp_api_reference.md) | [English](../../en/07_cpp_api_reference/types_error.md) | 한국어

# `types/error.hpp`

| 심볼 | 종류 | 설명 |
|---|---|---|
| [`Exception`](#exception-클래스) | 클래스 | 실패한 public 호출이 던지는 예외. `set_*()`·`reset_tactile_bias()`는 제외 |
| [`can_reconnect()`](#can_reconnect-함수) | 함수 | 같은 호출을 다시 시도해 복구할 수 있는 실패인지 |
| [`error_code`](#error_code-네임스페이스) | 네임스페이스 | error code 상수 (`types/error_codes.hpp`) |

---

## `Exception` 클래스

실패한 public 호출이 던지는 예외이며, `std::runtime_error` 클래스를 상속합니다. [`Hand`](hand.md#hand-클래스)의 `set_*()` 함수와 `reset_tactile_bias()` 함수는
거부하면 `false`를 반환하고 사유를 SDK log에 남깁니다.

### `Exception::Exception()`

```cpp
Exception(HandSide side, std::uint16_t code, std::string message);
Exception(std::uint16_t code, std::string message);
```

SDK가 예외를 만들 때 사용하는 생성자입니다.

- `side`가 있는 생성자: 한 로봇 핸드에 관한 실패. `what()` 함수는 `[left] [E<code>] <message>`
- `side`가 없는 생성자: 로봇 핸드가 없거나 두 손에 걸친 실패. `what()` 함수는 `[E<code>] <message>`

**Parameters**     ｜ `side`: 실패한 로봇 핸드 · `code`: error code · `message`: 실패 사유

---

### `Exception::code()`

```cpp
[[nodiscard]] std::uint16_t code() const noexcept;
```

**Returns**        ｜ error code (`E401`이면 `401`)<br>
**Notes**          ｜ 백의 자리가 원인을 확인할 곳입니다([13.1.2 Error code 범위](../13_error_messages.md#12-error-code-범위)).
비교할 때는 [`error_code`](#error_code-네임스페이스)의 상수를 사용하십시오

---

## `can_reconnect()` 함수

```cpp
bool can_reconnect(std::uint16_t code) noexcept;
bool can_reconnect(const Exception& error) noexcept;
```

같은 호출을 다시 시도해 복구할 수 있는 실패인지 판단합니다. error code만으로 판단하고 상태를 변경하지
않습니다. 예외를 인자로 전달하면 그 예외의 [`code()`](#exceptioncode) 함수로 판단합니다.

- `true`: 케이블, 전원, CAN interface 같은 통신 경로의 실패(E3xx·E401·E403·E404)
- `false`: 다시 시도해도 같은 이유로 실패하는 그 밖의 error code
- `set_command()` 함수가 `false`를 반환했을 때: `Faulted` 상태이면 [`Diagnostics`](types_diagnostics.md#diagnostics-구조체) 구조체의
  `error_code` 필드에 원인의 error code가 있으므로 `can_reconnect(diagnostics.error_code)`로 판단합니다

**Parameters**     ｜ `code`: error code · `error`: SDK가 던진 예외<br>
**Returns**        ｜ 다시 시도해 복구할 수 있는 실패이면 `true`

---

## `error_code` 네임스페이스

`types/error_codes.hpp`에 있는 error code 상수입니다. [`code()`](#exceptioncode)나
[`Diagnostics`](types_diagnostics.md#diagnostics-구조체)의 `error_code` 필드와 비교할 때 숫자 대신 사용합니다. error code는 바뀌지
않으며 다른 원인에 다시 쓰지 않습니다. error code별 message와 조치는 [오류 메시지](../13_error_messages.md)에 있습니다.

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

// E5xx Actuator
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
