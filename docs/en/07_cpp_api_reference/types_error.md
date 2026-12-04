[← C++ API Reference](../07_cpp_api_reference.md) | English | [한국어](../../ko/07_cpp_api_reference/types_error.md)

# `types/error.hpp`

| Symbol | Kind | Description |
|---|---|---|
| [`Exception`](#exception--stdruntime_error) | class | The exception that a public call throws |
| [`can_reconnect()`](#can_reconnect) | function | Whether reconnecting might fix the failure |
| [`error_code`](#namespace-error_code) | namespace | Error code constants (`types/error_codes.hpp`) |

---

## `Exception` : `std::runtime_error`

### `Exception::Exception()`

```cpp
Exception(HandSide side, std::uint16_t code, std::string message);
Exception(std::uint16_t code, std::string message);
```

The constructors that the SDK uses to build an exception.

- Constructor with `side`: a failure about one robot hand. `what()` is `[left] [E<code>] <message>`
- Constructor without `side`: a failure with no robot hand, or one that spans both hands. `what()` is
  `[E<code>] <message>`

**Parameters**     ｜ `side`: the robot hand that failed · `code`: the error code · `message`: the reason for the failure<br>
**Notes**          ｜ Report a failure of your application with your application's own exception type, not this type

---

### `Exception::code()`

```cpp
[[nodiscard]] std::uint16_t code() const noexcept;
```

**Returns**        ｜ The error code (`401` for `E401`)<br>
**Notes**          ｜ The hundreds digit tells where to check for the cause
([13.1.2 Code ranges](../13_error_messages.md#12-code-ranges)). To compare, use a constant of
[`error_code`](#namespace-error_code)

---

## `can_reconnect()`

```cpp
bool can_reconnect(const Exception& error) noexcept;
```

Decides whether the failure might go away if you reconnect after fixing the cause. It looks only at the error
code, checks neither the PC nor the robot hand, and changes nothing. The application decides whether and when
to reconnect.

- `true`: E3xx, E401, E403, E404
- How to reconnect: [`clear_fault()`](hand.md#handclear_fault) in `Faulted`, [`connect()`](hand.md#handconnect) in
  `Disconnected`

**Parameters**     ｜ `error`: the exception that the SDK threw<br>
**Returns**        ｜ `true` if reconnecting might fix the failure

---

## namespace `error_code`

The error code constants in `types/error_codes.hpp`. Use them instead of numbers when you compare with
[`code()`](#exceptioncode) or with the `error_code` field of [`Diagnostics`](types_diagnostics.md#diagnostics). A
number never changes and is never reused for another cause. The message and the fix for each code are in
[Error messages](../13_error_messages.md).

```cpp
namespace aidin_hand2::error_code {
// E1xx Arguments and settings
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

// E2xx Call order
constexpr std::uint16_t kAlreadyConnected            = 201;
constexpr std::uint16_t kNotConnected                = 202;
constexpr std::uint16_t kInterrupted                 = 203;
constexpr std::uint16_t kNotRunning                  = 204;
constexpr std::uint16_t kNotHomed                    = 205;
constexpr std::uint16_t kHandRunning                 = 206;
constexpr std::uint16_t kHandDestroyed               = 207;

// E3xx CAN setup
constexpr std::uint16_t kInterfaceNotFound           = 301;
constexpr std::uint16_t kSocketPermissionDenied      = 302;
constexpr std::uint16_t kCanNotSupported             = 303;
constexpr std::uint16_t kCanFdNotConfigured          = 304;
constexpr std::uint16_t kInterfaceDown               = 305;
constexpr std::uint16_t kInterfaceOpenFailed         = 306;
constexpr std::uint16_t kOtherMaster                 = 307;

// E4xx Communication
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

// E6xx Control and communication loop
constexpr std::uint16_t kThreadStartFailed           = 601;
constexpr std::uint16_t kControlLoopTerminated       = 602;

// E9xx Unexpected errors
constexpr std::uint16_t kUnexpectedException         = 901;
constexpr std::uint16_t kInternalError               = 902;
}
```

The following example calls [`home()`](hand.md#handhome) only when the SDK rejected a command that was sent before
homing.

```cpp
try {
  hand.set_command(command);
} catch (const ah2::Exception& error) {
  if (error.code() != ah2::error_code::kNotHomed) throw;
  hand.home();
}
```
