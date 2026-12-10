[← C++ API Reference](../07_cpp_api_reference.md) | English | [한국어](../../ko/07_cpp_api_reference/types_diagnostics.md)

# `types/diagnostics.hpp`

| Symbol | Kind | Description |
|---|---|---|
| [`Alert`](#alert-enum) | enum | The alert level of the diagnostic result |
| [`ActuatorErrorCode`](#actuatorerrorcode-enum) | enum | The error code that an actuator reported |
| [`ActuatorIssue`](#actuatorissue-enum) | enum | A problem that the SDK detected and recorded for each actuator |
| [`ActuatorHealth`](#actuatorhealth-struct) | struct | The enable state, the issue and the error code of one actuator |
| [`LoopHealth`](#loophealth-struct) | struct | The period and the processing time of the control and communication loop |
| [`CommsStatus`](#commsstatus-enum) | enum | The receive or transmit status of one data kind |
| [`CommsHealth`](#commshealth-struct) | struct | The receive and transmit status and the period of each data kind |
| [`Diagnostics`](#diagnostics-struct) | struct | The values that you read with the [`get_diagnostics()`](hand.md#handget_diagnostics) function |

The enum values in this document do not change, and a new value uses the next number. The `to_string()` function of each enum returns the
value name that appears in the SDK log, and returns `"Unknown"` for a value outside the range.

---

## `Alert` enum

```cpp
enum class Alert : std::uint8_t {
  None  = 0,
  Warn  = 1,
  Error = 2,
};

constexpr const char* to_string(Alert alert) noexcept;
```

The alert level of a problem that the SDK detects from the other fields of the `Diagnostics` struct. When the `lifecycle` field is
`Disconnected`, it is always `None`.

| Value | Condition |
|---|---|
| `Error` | `lifecycle`: `Faulted`<br>`transmit_status`: `Failed`<br>`receive_status` of the actuator data: `Lost` or `Inactive`<br>An actuator whose `issue` is not `None`<br>An actuator whose `enabled` is `false` in the `Running` state |
| `Warn` | An actuator whose `actuator_error_code` is not `None`<br>`receive_status` of the tactile data: `Lost` or `Inactive`<br>`period_ms`: 3 ms or more |
| `None` | None of the `Error` and `Warn` conditions applies |

When the [`ConnectionMode`](types_config.md#connectionmode-enum) value is `TactileOnly`, the SDK excludes the actuator data and the actuators from
the `alert` calculation, and when it is `TactileExcluded`, the SDK excludes the tactile data. The `Inactive` value of the `receive_status`
field meets the condition from 1 s after the first data arrives.

---

## `ActuatorErrorCode` enum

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

The error code that an actuator reports by itself. What the SDK does for an actuator that reported an error is in
[6.8.5.2 Actuators that reported an error](../06_cpp_usage_guide.md#852-actuators-that-reported-an-error), and the cause for each value is in
[13.9.1 Actuator error codes](../13_error_messages.md#91-actuator-error-codes).

---

## `ActuatorIssue` enum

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

A problem that the SDK detected and recorded for each actuator. The condition that records each value and the condition that clears it are
in [13.9.2 Actuator issues](../13_error_messages.md#92-actuator-issues).

---

## `ActuatorHealth` struct

| Field | Type | Normal value | Description |
|---|---|---|---|
| `enabled` | `bool` | `Running` state: `true`<br>Other states: `false` | Whether the actuator is enabled |
| `issue` | [`ActuatorIssue`](#actuatorissue-enum) | `None` | A problem that the SDK detected and recorded for the actuator |
| `actuator_error_code` | [`ActuatorErrorCode`](#actuatorerrorcode-enum) | `None` | The error that the actuator currently reports |

For an actuator that you specify in the `disabled_actuators` field of the [`HandConfig`](types_config.md#handconfig-struct) struct, every field has
the default value (`false`, `None`, `None`).

---

## `LoopHealth` struct

| Field | Type | Normal value | Description |
|---|---|---|---|
| `cycles` | `std::uint64_t` | A value that keeps increasing | The cumulative number of runs of the control and communication loop |
| `deadline_misses` | `std::uint64_t` | A value that does not increase | The number of times that the processing time of one run of the control and communication loop exceeded the control and communication period (2 ms) |
| `period_ms` | `double` | Near 2 ms | The average of the control and communication period measured over the last 1 s (ms) |
| `compute_ms` | `double` | Less than 2 ms | The processing time of the last run of the control and communication loop (ms) |

---

## `CommsStatus` enum

```cpp
enum class CommsStatus : std::uint8_t {
  Inactive = 0,
  Ok       = 1,
  Lost     = 2,
  Failed   = 3,
};

constexpr const char* to_string(CommsStatus status) noexcept;
```

| Value | Receive | Transmit |
|---|---|---|
| `Inactive` | Nothing has been received yet in this connection | The SDK does not transmit a command<br>When it transmits a command: the `Running` state, and while the `stop()` or `clear_fault()` function runs |
| `Ok` | Received within 100 ms | Transmitted within 100 ms |
| `Lost` | Nothing received for more than 100 ms after receiving started | - |
| `Failed` | - | The transmit failed and the lifecycle changed to `Faulted` with E404 |

What the SDK does when communication is lost is in [6.8.6.2 Communication loss](../06_cpp_usage_guide.md#862-communication-loss).

---

## `CommsHealth` struct

| Field | Type | Normal value | Description |
|---|---|---|---|
| `receive_status` | [`std::vector<CommsStatus>`](#commsstatus-enum) | `Ok` | The receive status of each data kind<br>Order: the [`receive_names`](types_description.md#handdescription-struct) field |
| `receive_interval_ms` | `std::vector<float>` | Actuator data: near 2 ms<br>Tactile data: near 10 ms | The receive period of each data kind (ms)<br>Order: the `receive_names` field |
| `transmit_status` | [`std::vector<CommsStatus>`](#commsstatus-enum) | `Running` state: `Ok` | The transmit status of the command<br>Order: the [`transmit_names`](types_description.md#handdescription-struct) field |
| `transmit_interval_ms` | `std::vector<float>` | `Running` state: near 2 ms | The transmit period of the command (ms)<br>Order: the `transmit_names` field |

A period value is a number only when the status is `Ok`, and it is NaN in any other status. The receive period is calculated from the time at which the
kernel received the frame, so it does not depend on the period of the control and communication loop.

In the `receive_names` field, the names `position`, `velocity`, `current` and `status` are actuator data, and the other 8 are tactile data. The `transmit_names` field
has 1 entry, `command`. In the log and in error messages, the SDK appends the CAN ID of the data kind after its name (for example `palm2 (0x238)`).

---

## `Diagnostics` struct

### `Diagnostics::Diagnostics()`

```cpp
Diagnostics() = default;
explicit Diagnostics(const HandDescription& description);
```

The constructor with the `description` argument sets the length of the `actuator_health` field to the `actuator_count` field value, the
receive array length of the `comms_health` field to the length of the `receive_names` field, and the transmit array length to the length of the `transmit_names` field.

**Parameters**     ｜ `description`: the [`HandDescription`](types_description.md#handdescription-struct) of the robot hand whose diagnostics you read

### Member variables

| Field | Type | Normal value | Description |
|---|---|---|---|
| `alert` | [`Alert`](#alert-enum) | `None` | The alert level |
| `lifecycle` | [`HandLifecycle`](types_state.md#handlifecycle-enum) | `Running` | The current lifecycle |
| `homing_state` | [`HomingState`](types_state.md#homingstate-enum) | `Succeeded` | The homing progress |
| `error_code` | `std::uint16_t` | `0` | The [error code](../13_error_messages.md#13-calls-refused-in-faulted) of the cause that changed the lifecycle to `Faulted`<br>`0` when the lifecycle is not `Faulted` |
| `actuator_health` | [`std::vector<ActuatorHealth>`](#actuatorhealth-struct) | The `actuator_error_code` and `issue` fields of every actuator are `None` | The status of each actuator<br>Length: [`actuator_count`](types_description.md#handdescription-struct) |
| `comms_health` | [`CommsHealth`](#commshealth-struct) | Every value of the `receive_status` and `transmit_status` fields is `Ok` | The receive and transmit status and the period of each data kind |
| `loop_health` | [`LoopHealth`](#loophealth-struct) | `period_ms` near 2 ms | The period and the processing time of the control and communication loop |
| `rejected_command_count` | `std::uint64_t` | A value that does not increase | The cumulative number of commands rejected in the [validation](types_command.md#validation) |

In the `Faulted` state, the field values are fixed at the values from when the control and communication loop stopped. When the
[`clear_fault()`](hand.md#handclear_fault) function that you called in the `Faulted` state succeeds, the `error_code` field value becomes `0`, and
when it fails, the value changes to the error code of the failure. In the `Disconnected` state, the `alert` field is `None` and the `error_code` field value is `0`, and
the other fields keep the values from the last time the robot hand was connected.
