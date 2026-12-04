[← C++ API Reference](../07_cpp_api_reference.md) | [English](../../en/07_cpp_api_reference/types_error.md) | 한국어

# `types/error.hpp`

| 심볼 | 종류 | 설명 |
|---|---|---|
| [`Exception`](#exception--stdruntime_error) | class | public 호출이 던지는 예외 |
| [`can_reconnect()`](#can_reconnect) | function | 다시 연결하면 나아질 수 있는 실패인지 |
| [`error_code`](#namespace-error_code) | namespace | 오류 번호 상수 (`types/error_codes.hpp`) |

---

## `Exception` : `std::runtime_error`

### `Exception::Exception()`

```cpp
Exception(HandSide side, std::uint16_t code, std::string message);
Exception(std::uint16_t code, std::string message);
```

SDK가 예외를 만들 때 쓰는 생성자입니다.

- `side`가 있는 생성자: 한 로봇 핸드에 관한 실패. `what()`은 `[left] [E<code>] <message>`
- `side`가 없는 생성자: 로봇 핸드가 없거나 두 손에 걸친 실패. `what()`은 `[E<code>] <message>`

**Parameters**     ｜ `side`: 실패한 로봇 핸드 · `code`: 오류 번호 · `message`: 실패 사유<br>
**Notes**          ｜ 애플리케이션의 실패는 이 타입이 아니라 애플리케이션의 예외 타입으로 알리십시오

---

### `Exception::code()`

```cpp
[[nodiscard]] std::uint16_t code() const noexcept;
```

**Returns**        ｜ 오류 번호 (`E401`이면 `401`)<br>
**Notes**          ｜ 백의 자리가 원인을 확인할 곳입니다([13.1.2 번호 범위](../13_error_messages.md#12-번호-범위)).
비교할 때는 [`error_code`](#namespace-error_code)의 상수를 쓰십시오

---

## `can_reconnect()`

```cpp
bool can_reconnect(const Exception& error) noexcept;
```

원인을 해결한 뒤 다시 연결하면 나아질 수 있는 실패인지 판단합니다. 오류 번호만 보며 PC나 로봇 핸드를 검사하지
않고, 아무것도 바꾸지 않습니다. 다시 연결할지와 언제 할지는 애플리케이션이 정합니다.

- `true`: E3xx·E401·E403·E404
- 다시 연결하는 방법: `Faulted` 상태이면 [`clear_fault()`](hand.md#handclear_fault), `Disconnected` 상태이면
  [`connect()`](hand.md#handconnect)

**Parameters**     ｜ `error`: SDK가 던진 예외<br>
**Returns**        ｜ 다시 연결하면 나아질 수 있는 실패이면 `true`

---

## namespace `error_code`

`types/error_codes.hpp`에 있는 오류 번호 상수입니다. [`code()`](#exceptioncode)나
[`Diagnostics`](types_diagnostics.md#diagnostics)의 `error_code` 필드와 비교할 때 숫자 대신 씁니다. 번호는 바뀌지
않으며 다른 원인에 다시 쓰지 않습니다. 번호별 message와 조치는 [오류 메시지](../13_error_messages.md)에 있습니다.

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

// E2xx 호출 순서
constexpr std::uint16_t kAlreadyConnected            = 201;
constexpr std::uint16_t kNotConnected                = 202;
constexpr std::uint16_t kInterrupted                 = 203;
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
constexpr std::uint16_t kQuickStopUnconfirmed        = 402;
constexpr std::uint16_t kReceiveLost                 = 403;
constexpr std::uint16_t kTransmitFailed              = 404;

// E5xx Actuator
constexpr std::uint16_t kNoResponse                  = 501;
constexpr std::uint16_t kErrorReported               = 502;
constexpr std::uint16_t kEnableTimeout               = 503;
constexpr std::uint16_t kHomingFailed                = 504;
constexpr std::uint16_t kQuickStopTimeout            = 505;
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

다음은 원점을 잡기 전에 명령을 보내 거부된 경우에만 [`home()`](hand.md#handhome)을 부르는 예입니다.

```cpp
try {
  hand.set_command(command);
} catch (const ah2::Exception& error) {
  if (error.code() != ah2::error_code::kNotHomed) throw;
  hand.home();
}
```
