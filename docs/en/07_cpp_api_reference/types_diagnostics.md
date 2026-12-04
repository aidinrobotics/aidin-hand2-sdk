[← C++ API Reference](../07_cpp_api_reference.md) | English | [한국어](../../ko/07_cpp_api_reference/types_diagnostics.md)

# `types/diagnostics.hpp`

| Symbol | Kind | Description |
|---|---|---|
| [`Alert`](#enum-alert) | enum | One value that summarizes all the diagnostics |
| [`ActuatorErrorCode`](#enum-actuatorerrorcode) | enum | The error code that an actuator reported |
| [`ActuatorIssue`](#enum-actuatorissue) | enum | A problem that the SDK recorded about an actuator |
| [`ActuatorHealth`](#actuatorhealth) | struct | The enable, issue and error code of one actuator |
| [`LoopHealth`](#loophealth) | struct | The period and compute time of the control and communication loop |
| [`Diagnostics`](#diagnostics) | struct | What [`get_diagnostics()`](hand.md#handget_diagnostics) returns |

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

A summary that the SDK computes from the other fields of `Diagnostics`. Start display and monitoring from this one
value, and look for the cause in the other fields. It is always `None` in `Disconnected`.

| Value | Condition |
|---|---|
| `Error` | `Faulted`, a lost actuator frame, an actuator with an `issue` recorded, or an actuator whose enable was lost in `Running` |
| `Warn` | An actuator that reports only an error code without an `issue`, a lost tactile frame, or `loop_health.period_ms` of 3 ms or more |
| `None` | None of the conditions above |

The SDK does not look at the frames and the actuators that [`ConnectionMode`](types_config.md#enum-connectionmode)
does not read. A frame that has never arrived 1 s after connecting counts as lost.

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

The `0x603F` error code that an actuator reports itself. The SDK does not apply commands to an actuator that
reported an error, and the control and communication loop keeps trying to clear the error on that actuator.
[`SafetyPolicy`](types_config.md#enum-safetypolicy) decides how the SDK counts errors while running and when it
stops. The fix for each value is in [13.9.1 Actuator error codes](../13_error_messages.md#91-actuator-error-codes).

---

## enum `ActuatorIssue`

```cpp
enum class ActuatorIssue : std::uint8_t {
  None                  = 0,
  NoResponse            = 1,   // sent no data since connecting (E501)
  EnableTimeout         = 2,   // run() did not enable it within 4 s (E503)
  ErrorLimitReached     = 3,   // the error count while running reached the safety policy limit (E507)
  StopUnconfirmed       = 4,   // did not confirm the quick stop (E402, E505)
  HomingEnableTimeout   = 5,   // homing steps 1 to 3 did not finish in time (E504)
  HomingDisableTimeout  = 6,
  HomingReEnableTimeout = 7,
  HomingSetHomeError    = 8,   // reported a homing error at homing step 6 (E504)
  HomingSetHomeTimeout  = 9,   // homing step 6 did not finish in time (E504)
  ErrorClearFailed      = 10,  // error not cleared in time while running, or by clear_fault() (E506)
};

constexpr const char* to_string(ActuatorIssue issue) noexcept;
```

A problem that the SDK recorded about that actuator. The SDK clears it to `None` when
[`connect()`](hand.md#handconnect), [`run()`](hand.md#handrun), [`home()`](hand.md#handhome) or
[`clear_fault()`](hand.md#handclear_fault) starts, and `NoResponse` stays while that condition lasts. When each
value is recorded is in [13.9.2 Actuator issues](../13_error_messages.md#92-actuator-issues).

---

## `ActuatorHealth`

| Field | Type | Description |
|---|---|---|
| `enabled` | `bool` | Whether the actuator is in Operation Enabled. `false` is normal when not `Running` |
| `issue` | [`ActuatorIssue`](#enum-actuatorissue) | The problem that the SDK recorded |
| `actuator_error_code` | [`ActuatorErrorCode`](#enum-actuatorerrorcode) | The error that the actuator reports now |

An actuator listed in the `disabled_actuators` field of [`HandConfig`](types_config.md#handconfig) has every field
at its default (`false`, `None`, `None`). An `actuator_error_code` with `issue` at `None` is a condition to watch
that the SDK has not yet recorded as a problem.

---

## `LoopHealth`

| Field | Type | Expected | Description |
|---|---|---|---|
| `cycles` | `std::uint64_t` | Keeps increasing | Cumulative cycles of the control and communication loop |
| `deadline_misses` | `std::uint64_t` | Does not grow | Cumulative cycles whose compute time exceeded the period (2 ms) |
| `period_ms` | `double` | Near `2.0` | Mean interval between cycle starts over the last second (ms) |
| `compute_ms` | `double` | Below the `period_ms` value | Compute time of the last cycle (ms) |

When `period_ms` is 3 ms or more, `alert` becomes `Warn`, and the SDK leaves one warning log when that change
happens.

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

The `lifecycle` field is an observation, not a request. In `Faulted`, the values stay fixed at the moment the
control and communication loop stopped, and the `error_code` field holds the cause. When
[`clear_fault()`](hand.md#handclear_fault) succeeds, `error_code` becomes `0`, and when it fails, `error_code`
changes to the code of the failed call. In `Disconnected`, the values from the last connection remain.

The `link_health` field holds, for each CAN frame, the mean interval (ms) at which that frame arrived over the last
second, in the order of the `frame_names` field of [`HandDescription`](types_description.md#handdescription). When
normal it is near 2 ms for the actuator frames and near 10 ms for the tactile frames.

| Value | Meaning |
|---|---|
| `0` | Never arrived in this connection |
| `-1` | Not arrived for 100 ms, counted as lost |
| Positive | Mean interval over the last second (ms) |

On Gen2 and Gen2B, the `frame_names` field holds the frames in this order.

| Index | `frame_names` | Frame |
|---|---|---|
| 0 to 3 | `position` · `velocity` · `current` · `status_word` | 4 actuator frames |
| 4 to 8 | `thumb` · `index` · `middle` · `ring` · `baby` | 5 finger tactile frames |
| 9 to 11 | `palm1_upper` · `palm1_lower` · `palm2` | 3 palm tactile frames |

The example below prints each frame name with its receive interval.

```cpp
const ah2::HandDescription& description = hand.get_description();
const ah2::Diagnostics diagnostics = hand.get_diagnostics();
for (std::size_t i = 0; i < description.frame_names.size(); ++i) {
  std::printf("%s %.2f ms\n", description.frame_names[i].c_str(), diagnostics.link_health[i]);
}
```

There is no error message or exception history in here. To investigate a cause, read the log and the application's
own exception records alongside it. The `Diagnostics` at the moment of `Faulted` is also written to the log as a
table ([8.5 Log record](../08_cpp_logging.md#5-log-record)).

---

### `Diagnostics::Diagnostics()`

```cpp
Diagnostics() = default;
explicit Diagnostics(const HandDescription& description);
```

The constructor that takes `description` makes the `actuator_health` field with `actuator_count` entries and the
`link_health` field with as many entries as the `frame_names` field. When a value made this way is the `out`
argument of [`get_diagnostics()`](hand.md#handget_diagnostics), even the first call does not allocate memory.

**Parameters**     ｜ `description`: the [`HandDescription`](types_description.md#handdescription) of the robot hand whose diagnostics you read<br>
**Notes**          ｜ A default-constructed value can also go to `get_diagnostics()`, and the first call sets the array lengths
