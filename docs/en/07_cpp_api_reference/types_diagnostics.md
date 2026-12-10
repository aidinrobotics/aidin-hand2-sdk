[← C++ API Reference](../07_cpp_api_reference.md) | English | [한국어](../../ko/07_cpp_api_reference/types_diagnostics.md)

# `types/diagnostics.hpp`

| Symbol | Kind | Description |
|---|---|---|
| [`Alert`](#enum-alert) | enum | One value that summarizes all the diagnostics |
| [`ActuatorErrorCode`](#enum-actuatorerrorcode) | enum | The error code that an actuator reported |
| [`ActuatorIssue`](#enum-actuatorissue) | enum | A problem that the SDK recorded about an actuator |
| [`ActuatorHealth`](#actuatorhealth) | struct | The enable, issue and error code of one actuator |
| [`LoopHealth`](#loophealth) | struct | The period and compute time of the control and communication loop |
| [`Diagnostics`](#diagnostics) | struct | What [`get_diagnostics()`](hand.md#handget_diagnostics) fills in |

The enum values in this document do not change, and a new value takes the next number. The `to_string()` of each
enum returns the name used in logs, and returns `"Unknown"` for a value out of range.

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

A summary that the SDK computes from the fields of `Diagnostics` other than `alert`. It is always `None` in `Disconnected`.

| Value | Condition |
|---|---|
| `Error` | `Faulted`, a lost actuator frame, an actuator with an `issue` recorded, or an actuator whose enable was lost in `Running` |
| `Warn` | An actuator that reports only an error code without an `issue`, a lost tactile frame, or `loop_health.period_ms` of 3 ms or more |
| `None` | None of the conditions above |

The SDK leaves the frames and the actuators that [`ConnectionMode`](types_config.md#enum-connectionmode) does not
use out of the `alert` computation. The SDK counts a frame as lost when it has never arrived 1 s after connecting.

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

The error code that an actuator reports itself. What the SDK does with an actuator that reported an error is in
[6.8.1 Actuator errors](../06_cpp_usage_guide.md#81-actuator-errors), and the values and codes are in
[13.9.1 Actuator error codes](../13_error_messages.md#91-actuator-error-codes).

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

A problem that the SDK recorded about that actuator. When the SDK records and clears each value is in
[13.9.2 Actuator issues](../13_error_messages.md#92-actuator-issues).

---

## `ActuatorHealth`

| Field | Type | Description |
|---|---|---|
| `enabled` | `bool` | Whether the actuator is in Operation Enabled. `false` is normal when not `Running` |
| `issue` | [`ActuatorIssue`](#enum-actuatorissue) | The problem that the SDK recorded |
| `actuator_error_code` | [`ActuatorErrorCode`](#enum-actuatorerrorcode) | The error that the actuator reports now |

An actuator listed in the `disabled_actuators` field of [`HandConfig`](types_config.md#handconfig) has every field
at its default (`false`, `None`, `None`).

---

## `LoopHealth`

| Field | Type | Expected | Description |
|---|---|---|---|
| `cycles` | `std::uint64_t` | Keeps increasing | Cumulative cycles of the control and communication loop |
| `deadline_misses` | `std::uint64_t` | Does not grow | Cumulative cycles whose compute time exceeded the period (2 ms) |
| `period_ms` | `double` | Near `2.0` | Mean interval between cycle starts over the last second (ms) |
| `compute_ms` | `double` | Below `2.0` | Compute time of the last cycle (ms) |

---

## `Diagnostics`

| Field | Type | Expected | Description |
|---|---|---|---|
| `alert` | [`Alert`](#enum-alert) | `None` | Summary of all the fields below |
| `lifecycle` | [`HandLifecycle`](types_state.md#enum-handlifecycle) | `Running` | The state that the [`Hand`](hand.md#hand) was observed to reach |
| `homing_state` | [`HomingState`](types_state.md#enum-homingstate) | `Succeeded` | Origin state |
| `error_code` | `std::uint16_t` | `0` | The [error code](../13_error_messages.md#13-calls-refused-in-faulted) of the event that made the `lifecycle` value `Faulted`. `0` when not `Faulted` |
| `actuator_health` | `std::vector<ActuatorHealth>` | No `issue` or error | State of each actuator, [`actuator_count`](types_description.md#handdescription) values. [`ActuatorHealth`](#actuatorhealth) |
| `link_health` | `std::vector<float>` | Near 2 ms for actuator frames, 10 ms for tactile frames | Receive interval of each CAN frame (ms), in `frame_names` order |
| `loop_health` | [`LoopHealth`](#loophealth) | `period_ms` near 2 ms | Period and compute time of the control and communication loop |
| `rejected_command_count` | `std::uint64_t` | Does not grow | Number of commands rejected by [Validation](types_command.md#validation) |

In `Faulted`, the fields stay fixed at the moment the control and communication loop stopped, and the
`error_code` field holds the cause. When
[`clear_fault()`](hand.md#handclear_fault) succeeds, `error_code` becomes `0`, and when it fails, `error_code`
changes to the code of the failed call. In `Disconnected`, the values from the last connection remain.

The values of the `link_health` field mean the following.

| Value | Meaning |
|---|---|
| `0` | Never arrived in this connection |
| `-1` | Not arrived for 100 ms, counted as lost |
| Positive | Mean interval over the last second (ms) |

What the SDK does when a frame is lost is in [6.8.2 Communication loss](../06_cpp_usage_guide.md#82-communication-loss).

In the `frame_names` field of Gen2 and Gen2B, `position`, `velocity`, `current` and `status_word` are actuator
frames, and the other 8 are tactile frames. The log and the error messages append the CAN ID of the robot hand
that left the message to a frame name (for example, `palm2 (0x238)`).

---

### `Diagnostics::Diagnostics()`

```cpp
Diagnostics() = default;
explicit Diagnostics(const HandDescription& description);
```

The constructor that takes the `description` argument makes the `actuator_health` field with `actuator_count`
entries and the `link_health` field with as many entries as the `frame_names` field.

**Parameters**     ｜ `description`: the [`HandDescription`](types_description.md#handdescription) of the robot hand whose diagnostics you read
