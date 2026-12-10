[← C++ API Reference](../07_cpp_api_reference.md) | English | [한국어](../../ko/07_cpp_api_reference/types_error.md)

# `types/error.hpp`

| Symbol | Kind | Description |
|---|---|---|
| [`Exception`](#exception-class) | class | The exception that an SDK function or constructor throws when a call fails<br>Excludes the `set_*()` functions and the `reset_tactile_bias()` function |
| [`can_reconnect()`](#can_reconnect-function) | function | Decides whether the failure can be recovered by retrying the same call |
| [`error_code`](#error_code-namespace) | namespace | The error code constants (`types/error_codes.hpp`) |

---

## `Exception` class

The exception that an SDK function or constructor throws when a call fails. It inherits from the `std::runtime_error` class.
When a request is rejected, the `set_*()` functions and the `reset_tactile_bias()` function of the
[`Hand`](hand.md#hand-class) class return `false`, and the SDK writes the reason for the rejection to the log.

### `Exception::Exception()`

```cpp
Exception(HandSide side, std::uint16_t code, std::string message);
Exception(std::uint16_t code, std::string message);
```

The constructors that the SDK uses to create an exception object.

- The constructor with the `side` argument: a failure about one robot hand. The `what()` function returns a string in the form
  `[left] [E<code>] <message>`
- The constructor without the `side` argument: a failure for which no robot hand can be identified, or a failure that spans 2 robot hands.
  The `what()` function returns a string in the form `[E<code>] <message>`

**Parameters**     ｜ `side`: the robot hand that failed · `code`: the error code · `message`: the reason for the failure

---

### `Exception::code()`

```cpp
[[nodiscard]] std::uint16_t code() const noexcept;
```

**Returns**        ｜ The error code (`401` for `E401`)<br>
**Notes**          ｜ The hundreds digit of the error code is the category of the cause
([13.1.2 Code ranges](../13_error_messages.md#12-code-ranges)). To compare, use a constant of the
[`error_code`](#error_code-namespace) namespace

---

## `can_reconnect()` function

```cpp
bool can_reconnect(std::uint16_t code) noexcept;
bool can_reconnect(const Exception& error) noexcept;
```

Decides whether the failure can be recovered by retrying the same call. It decides from the error code alone and does not
change the state. When you pass an exception object, it decides from the error code that the [`code()`](#exceptioncode)
function of the exception object returns.

- `true`: a failure of the communication path, such as the cable, the power or the CAN interface (E3xx, E401, E403, E404)
- `false`: any other error code. A retry fails for the same cause
- When the `set_command()` function returns `false` and the lifecycle is `Faulted`:
  pass the `error_code` field of the [`Diagnostics`](types_diagnostics.md#diagnostics-struct) struct and decide with
  `can_reconnect(diagnostics.error_code)`

**Parameters**     ｜ `code`: the error code · `error`: the exception that the SDK threw<br>
**Returns**        ｜ `true` for a failure that a retry can recover

---

## `error_code` namespace

The error code constants in the `types/error_codes.hpp` file. Use them instead of numbers when you compare with the return value of the
[`code()`](#exceptioncode) function or with the `error_code` field of the
[`Diagnostics`](types_diagnostics.md#diagnostics-struct) struct. The value of a constant does not change, and the SDK does not reuse a value for
another cause. The message and the fix for each error code are in
[13. Error messages and fixes](../13_error_messages.md).

The constants are the following.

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
constexpr std::uint16_t kHandModelMismatch           = 111;
constexpr std::uint16_t kCommandValueInvalid         = 112;
constexpr std::uint16_t kWorkspaceClampInvalid       = 113;

// E2xx Call order
constexpr std::uint16_t kAlreadyConnected            = 201;
constexpr std::uint16_t kNotConnected                = 202;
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

// E6xx Control and communication loop
constexpr std::uint16_t kThreadStartFailed           = 601;
constexpr std::uint16_t kControlLoopTerminated       = 602;

// E9xx Unexpected errors
constexpr std::uint16_t kUnexpectedException         = 901;
constexpr std::uint16_t kInternalError               = 902;
}
```
