[← AIDIN Hand Gen2 SDK](../../README.md) | English | [한국어](../ko/13_error_messages.md)

# Error messages and fixes

Look up the error code that the SDK puts on an exception or a log line (`E401` and so on) to find its
cause and fix. For call order and background see the [C++ usage guide](06_cpp_usage_guide.md), and
for symbols and fields see the [API reference](07_cpp_api_reference.md). For how to record and send the
log, see [C++ logging](08_cpp_logging.md).

## Contents

&nbsp;&nbsp;[**1. Reading a message**](#1-reading-a-message)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[1.1 Message format](#11-message-format)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[1.2 Code ranges](#12-code-ranges)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[1.3 Calls refused in Faulted](#13-calls-refused-in-faulted)<br>
&nbsp;&nbsp;[**2. E1xx Arguments and settings**](#2-e1xx-arguments-and-settings)<br>
&nbsp;&nbsp;[**3. E2xx Call order**](#3-e2xx-call-order)<br>
&nbsp;&nbsp;[**4. E3xx CAN setup**](#4-e3xx-can-setup)<br>
&nbsp;&nbsp;[**5. E4xx Communication**](#5-e4xx-communication)<br>
&nbsp;&nbsp;[**6. E5xx Actuator**](#6-e5xx-actuator)<br>
&nbsp;&nbsp;[**7. E6xx Control and communication loop**](#7-e6xx-control-and-communication-loop)<br>
&nbsp;&nbsp;[**8. E9xx Unexpected errors**](#8-e9xx-unexpected-errors)<br>
&nbsp;&nbsp;[**9. Actuator error codes and issues**](#9-actuator-error-codes-and-issues)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.1 Actuator error codes](#91-actuator-error-codes)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.2 Actuator issues](#92-actuator-issues)

## 1. Reading a message

### 1.1 Message format

The `what()` of [`Exception`](07_cpp_api_reference/types_error.md#exception--stdruntime_error) and the
error lines of the log share one shape.

```text
[<side>] [E<code>] cannot <action>: <reason> (<detail>)    the what() of an exception, the log line of a rejected set_*() call
[<side>] [E<code>] <event> (<detail>)                      an event that appears in the log only
```

- The messages under each code below leave out `[<side>]` and start from the code.
- On a rejection the `set_*()` functions and `reset_tactile_bias()` return `false`, and the SDK writes the same message to the log ([8.5 Log record](08_cpp_logging.md#5-log-record)).
- Each code lists its cause, state and fix. Where they differ per function, they are split, as in "If `stop()` failed".
- `destroy()` does not throw even when it cannot confirm the stop. It writes the same message to the log instead.

For the event that made the hand `Faulted` and for a failure whose cause lies outside the application
code, the log file also holds the Diagnostics table of that moment. How to read the table is in
[8.5 Log record](08_cpp_logging.md#5-log-record).

### 1.2 Code ranges

The hundreds digit tells where to look for the cause.

| Code | Where to look |
|---|---|
| E1xx | An argument passed to a function or a `HandConfig` setting is wrong |
| E2xx | Call order. The current lifecycle does not allow the call |
| E3xx | CAN setup of the PC. The CAN interface could not be opened |
| E4xx | Communication. Frames from the robot hand do not arrive, or sending fails |
| E5xx | Actuator. An actuator does not respond, reports an error, or does not reach the requested state |
| E6xx | The control and communication loop of the SDK |
| E9xx | Unexpected error. An SDK internal error |

E3xx, E401, E403 and E404 are failures that can go away when you connect again after fixing the cause,
and [`can_reconnect()`](07_cpp_api_reference/types_error.md#can_reconnect) returns `true` for them.

If the fix for a code does not solve the problem, or the same error keeps coming back, report it with
the SDK log and the `what()` that the application recorded. Report a code marked as an SDK internal error
right away. Reports go to the issue tracker linked in [Build and installation](05_sdk_build_and_install.md).

### 1.3 Calls refused in Faulted

When the `lifecycle` value is `Faulted`, the only state transition functions allowed are
[`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) and
[`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect). The SDK rejects the other state transition
functions and [`set_command()`](07_cpp_api_reference/hand.md#handset_command),
[`set_tactile_bias()`](07_cpp_api_reference/hand.md#handset_tactile_bias) and
[`reset_tactile_bias()`](07_cpp_api_reference/hand.md#handreset_tactile_bias) with the code of the event that
made the hand `Faulted`. A state transition function throws that code, and the other three return `false` and
leave the same message in the log.

```text
[E<code>] cannot <action>: hand faulted (<event>)
```

- Cause: the code and the text in parentheses name the event that made the hand `Faulted`. The `error_code` field of [`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics) holds the same code
- State: stays `Faulted`
- Fix: follow the fix for the `E<code>` code, then call `clear_fault()`

| `<event>` | Code |
|---|---|
| `stop not confirmed` | [E402](#5-e4xx-communication) |
| `communication lost` | [E403](#5-e4xx-communication) |
| `CAN TX failed` | [E404](#5-e4xx-communication) |
| `stop timed out` | [E505](#6-e5xx-actuator) |
| `actuator errors not cleared: <list>` | [E506](#6-e5xx-actuator) |
| `actuator error limit reached: <list>` | [E507](#6-e5xx-actuator) |
| `control loop terminated` | [E602](#7-e6xx-control-and-communication-loop) |
| `fault clear failed` | The code of the failed `clear_fault()` (E3xx, E401, E501 and so on) |

`<list>` is actuator indices and error names joined by commas, as in `2 OverCurrentError`. When no cause
was recorded for `Faulted`, the SDK rejects calls with E902 and `hand faulted` without parentheses. E902
is an SDK internal error.

## 2. E1xx Arguments and settings

A call that fails with an E1xx code changes nothing. Fix the value and call again.

- The [`HandConfig`](07_cpp_api_reference/types_config.md#handconfig) constructor throws the E101 to E103 that start with `cannot create HandConfig`, and these do not appear in the log.
- The E105 to E109 and E112 messages that start with `cannot set` come as warn level log lines, not as exceptions.
  The function returns `false` and keeps the previous command or settings
  ([6.5.2.2 Rejected by value](06_cpp_usage_guide.md#522-rejected-by-value)).

---

```text
[E101] cannot create HandConfig: interface_name must not be empty
```

- Cause: the first constructor argument is an empty string

```text
[E102] cannot create HandConfig: hand_side must be HandSide::Left or HandSide::Right
```

- Cause: the `hand_side` value is outside the enum

```text
[E103] cannot create HandConfig: hand_model must be HandModel::Gen2 or HandModel::Gen2B
[E103] cannot create hand: hand_model must be HandModel::Gen2 or HandModel::Gen2B
[E103] cannot get description: hand_model must be HandModel::Gen2 or HandModel::Gen2B
[E103] cannot compute kinematics: hand_model must be HandModel::Gen2 or HandModel::Gen2B
```

- Cause: the `hand_model` value passed to the `HandConfig` constructor, [`create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate), [`get_description()`](07_cpp_api_reference/types_description.md#get_description) or the [kinematics functions](07_cpp_api_reference/hand_kinematics.md) is outside the enum
- Fix: convert a string with [`parse_hand_model()`](07_cpp_api_reference/types_description.md#parse_hand_model)

```text
[E104] cannot <action>: connection mode is tactile only
```

- Cause: [`run()`](07_cpp_api_reference/hand.md#handrun) or [`home()`](07_cpp_api_reference/hand.md#handhome) was called on a hand whose `connection_mode` field is `ConnectionMode::TactileOnly`
- Fix: to control the actuators, create the hand again with a `HandConfig` whose [`ConnectionMode`](07_cpp_api_reference/types_config.md#enum-connectionmode) is `TactileIncluded` or `TactileExcluded`

```text
[E105] cannot set max effort: limit contains NaN/Inf
```

- Cause: the argument of [`set_max_effort()`](07_cpp_api_reference/hand.md#handset_max_effort) holds a NaN or Inf. The SDK does not reject values outside the range but clamps them to `[0, 2000]`

```text
[E106] cannot set controller config: joint position cutoff_freq and deadband must be finite and >= 0
```

- Cause: one of the `cutoff_freq` and `deadband` values of [`JointPositionConfig`](07_cpp_api_reference/types_config.md#jointpositionconfig) is non-finite or negative

```text
[E107] cannot set controller config: joint impedance stiffness must be finite and in [0, 1]
```

- Cause: the `stiffness` array of [`JointImpedanceConfig`](07_cpp_api_reference/types_config.md#jointimpedanceconfig) holds a value that is non-finite or outside `[0, 1]`

```text
[E108] cannot set controller config: joint impedance cutoff_freq must be finite and >= 0
```

- Cause: the `cutoff_freq` value of `JointImpedanceConfig` is non-finite or negative

```text
[E109] cannot set command: target has <n> values, expected <count>
[E109] cannot clamp command: target has <n> values, expected <count>
[E109] cannot set max effort: limit has <n> values, expected <count>
[E109] cannot set controller config: stiffness has <n> values, expected <count>
[E109] cannot compute kinematics: <input> has <n> values, expected <count>
```

- Cause: the length of the array passed in differs from the length of the robot hand's model. An empty vector also gets this code. `<count>` is the value of the [`HandDescription`](07_cpp_api_reference/types_description.md#handdescription) field in the table below
- State: [`set_command()`](07_cpp_api_reference/hand.md#handset_command) and the settings functions return `false` and keep the previous command or values. `set_command()` does not increase the `rejected_command_count` field. `clamp()` and the kinematics functions throw this code and leave the argument that receives the result unchanged
- Fix: make the array the length that [`Hand::get_description()`](07_cpp_api_reference/hand.md#handget_description) returns. A command made as in `JointPositionCommand command(hand.get_description());` has the right length

| Message | Array | `<count>` |
|---|---|---|
| `cannot set command` | `target` of a joint command | `active_joint_count` |
| `cannot set command` | `target` of an actuator command | `actuator_count` |
| `cannot clamp command` | `target` of a joint command whose `clamp(description)` was called | `active_joint_count` |
| `cannot set max effort` | `limit` passed to `set_max_effort()` | `actuator_count` |
| `cannot set controller config` | `stiffness` of `JointImpedanceConfig` | `active_joint_count` |
| `cannot compute kinematics: encoder` | `encoder` passed to [`fk_actuator_to_joint()`](07_cpp_api_reference/hand_kinematics.md#fk_actuator_to_joint) | `actuator_count` |
| `cannot compute kinematics: active_joint` | `active_joint` passed to [`ik_joint_to_actuator()`](07_cpp_api_reference/hand_kinematics.md#ik_joint_to_actuator) | `active_joint_count` |

```text
[E110] cannot read tactile: <area> has <size> taxels, asked for <index>
```

- Cause: a value was read from an area taken out of [`TactileState`](07_cpp_api_reference/types_state.md#tactilestate) with an index at or past the area's taxel count. An area that the robot hand does not have has 0 taxels
- Fix: keep the index below the `size()` of that area

```text
[E111] cannot <action>: hand_model is <configured>, the hand reports <reported>
```

- Cause: the model that the robot hand reported differs from the `hand_model` field of [`HandConfig`](07_cpp_api_reference/types_config.md#handconfig)
- State: the connection closes, and `connect()` leaves the hand `Disconnected`. A `clear_fault()` called from `Faulted` leaves the hand `Faulted` with this code as the cause
- Fix: create the hand again with a `HandConfig` whose `hand_model` field is the robot hand's model

```text
[E112] cannot set command: target contains NaN/Inf or a value out of range
```

- Cause: the `target` field of the command passed to `set_command()` holds a NaN or an Inf, or the `target` field of an [`ActuatorPositionCommand`](07_cpp_api_reference/types_command.md#actuatorpositioncommand) holds a value outside the `int32` range
- State: `set_command()` returns `false` and the SDK keeps sending the previous command. The `rejected_command_count` field of [`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics) grows by 1
- Fix: make the `target` field meet the conditions in [Validation](07_cpp_api_reference/types_command.md#validation)

## 3. E2xx Call order

The current state does not allow the call. Except for E203, a call that fails with an E2xx code changes nothing.
Check the current lifecycle with [`get_lifecycle()`](07_cpp_api_reference/hand.md#handget_lifecycle), and see the table in
[6.2.2 State transition calls](06_cpp_usage_guide.md#22-state-transition-calls) for the calls that each
state allows.

---

```text
[E201] cannot connect hand: already connected
```

- Cause: [`connect()`](07_cpp_api_reference/hand.md#handconnect) was called in `Running`. In `Connected` it does nothing and succeeds
- Fix: to connect again, call [`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect), then `connect()`

```text
[E202] cannot <action>: not connected
```

- Cause: [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault), [`run()`](07_cpp_api_reference/hand.md#handrun), [`stop()`](07_cpp_api_reference/hand.md#handstop), [`home()`](07_cpp_api_reference/hand.md#handhome), [`set_command()`](07_cpp_api_reference/hand.md#handset_command), [`set_tactile_bias()`](07_cpp_api_reference/hand.md#handset_tactile_bias) or [`reset_tactile_bias()`](07_cpp_api_reference/hand.md#handreset_tactile_bias) was called in `Disconnected`
- Fix: call `connect()` first

```text
[E203] cannot <action>: interrupted by <call>
```

- Cause: another thread called `stop()` or `disconnect()`, or destroyed the hand, while `connect()`, `clear_fault()`, `run()` or `home()` was waiting. `<call>` is the call that interrupted it. When `auto_home` is `true`, `run()` also throws this message, starting with `cannot home hand`
- If `connect()` was interrupted: the `lifecycle` value is `Disconnected`
- If `clear_fault()` was interrupted: `Connected` when called from `Connected`, `Faulted` with this number as the cause when called from `Faulted`
- If `run()` or `home()` was interrupted: the SDK confirms the stop, and the hand becomes `Connected`
- Fix: after the interrupting call finishes, call the same function again if you need to

```text
[E204] cannot set command: not running
```

- Cause: `set_command()` was called in `Connected`, or before `run()` confirmed the enable
- State: `set_command()` returns `false` and the previous command does not change
- Fix: send the command again after `run()` succeeds

```text
[E205] cannot set command: not homed
```

- Cause: a command other than [`Idle`](07_cpp_api_reference/types_command.md#idle) was sent before homing succeeded
- State: `set_command()` returns `false` and the previous command does not change
- Fix: send the command again after `home()` succeeds

```text
[E206] cannot clear fault: running
```

- Cause: `clear_fault()` was called in `Running`
- Fix: call it after `stop()` makes the hand `Connected`

```text
[E207] cannot use hand: hand is destroyed
```

- Cause: a destroyed hand was called. [`destroy()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy) or `destroy_all()` has already finished or is running on another thread, or the manager was destroyed before the handle
- State: the `set_*()` functions and `reset_tactile_bias()` return `false`. The other functions throw this code
- Fix: do not use a destroyed handle. Create a new one with [`create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate) if you need one, and destroy the manager after its handles

## 4. E3xx CAN setup

E3xx codes come when `connect()`, or `clear_fault()` called in `Faulted`, could not open the CAN interface. Fix
the cause and call the failed function again.

- If `connect()` failed: the `lifecycle` value stays `Disconnected`.
- If `clear_fault()` failed: the hand stays `Faulted` with this code as the cause, and the message starts
  with `cannot clear fault`.

---

```text
[E301] cannot connect hand: CAN interface '<name>' not found
```

- Cause: no network interface has the name `<name>`. The name is wrong, or the CAN adapter is not connected
- Fix: check the name with `ip link` and set that name in the `interface_name` field of [`HandConfig`](07_cpp_api_reference/types_config.md#handconfig)

```text
[E302] cannot connect hand: permission denied opening CAN socket on '<name>'
```

- Cause: the OS refused to open a CAN socket. Opening a CAN socket does not need root, so the environment running the process (a container, or a security policy such as AppArmor or SELinux) is blocking it
- Fix: check that the run environment allows CAN sockets

```text
[E303] cannot connect hand: CAN not supported by the kernel
```

- Cause: the kernel could not load its CAN modules (`can`, `can_raw`)
- Fix: run `sudo modprobe can can_raw`. For a kernel you built yourself, check `CONFIG_CAN` and `CONFIG_CAN_RAW` in [3.2.5 Configure the kernel](03_real_time_kernel_setup.md#25-configure-the-kernel)

```text
[E304] cannot connect hand: kernel or interface '<name>' is not configured for CAN-FD (CAN_RAW_FD_FRAMES)
```

- Cause: the kernel does not accept the CAN FD option of the CAN socket (`CAN_RAW_FD_FRAMES`)
- Fix: with the command in [4.1.4 Verify the link](04_can_fd_setup.md#14-verify-the-link), check that the interface is set to CAN FD (`<FD>`)

```text
[E305] cannot connect hand: CAN interface '<name>' is down
```

- Cause: the interface is DOWN
- Fix: bring the interface `up` as in [4.1.3 Bring up that interface](04_can_fd_setup.md#13-bring-up-that-interface)

```text
[E306] cannot connect hand: CAN interface '<name>' could not be opened (<reason>)
```

- Cause: the interface could not be opened for a reason other than E301 to E305. `<reason>` is the error description that the OS returned
- Fix: bring the interface `up` again as in [CAN FD setup](04_can_fd_setup.md#1-bring-up-the-interface)

```text
[E307] cannot connect hand: another master is commanding this hand on <name>
```

- Cause: another program is sending commands to this robot hand. It can be a program on the same computer or on another computer connected to the same CAN bus
- Fix: stop the other program and call the failed function again

## 5. E4xx Communication

An E4xx code means that communication between the PC and the robot hand has broken. Check the
following first.

1. The robot hand is powered on
2. The CAN cable is connected
3. The interface is set to CAN FD (`<FD>`), checked with the command in [4.1.4 Verify the link](04_can_fd_setup.md#14-verify-the-link). If not, bring it `up` again as in [4.1.3 Bring up that interface](04_can_fd_setup.md#13-bring-up-that-interface)
4. `interface_name` and `hand_side` match the robot hand actually connected. The SDK receives frames only from the side that `hand_side` sets

After you restore communication, make the call listed under each code again.

> [!WARNING]
> While communication is broken, the SDK cannot send a stop. If the robot hand is powered on, the
> actuators hold the last command that they received.

---

```text
[E401] cannot connect hand: no data received from <name> within 10 s
[E401] cannot connect hand: no <frames> frames from <name> within 10 s
```

- Cause: `connect()` did not receive the frames it needs within 10 seconds. The first line is for when no frame of this robot hand arrived at all, and the second is for when only some frames arrived, with `<frames>` giving the name and CAN ID of each frame that did not arrive. The [`ConnectionMode`](07_cpp_api_reference/types_config.md#enum-connectionmode) and the `tactile_safety_policy` field decide which frames are needed
- If `connect()` failed: the `lifecycle` value stays `Disconnected`. Fix the cause, then call `connect()` again
- If `clear_fault()` failed: the message starts with `cannot clear fault`, and the `lifecycle` value stays `Faulted` with this code as the cause. Call `clear_fault()` again
- For a robot hand without tactile sensors, or with them turned off: set `connection_mode` to `TactileExcluded`, or set `tactile_safety_policy` to `LooseSafe`

```text
[E402] cannot stop hand: stop not confirmed (CAN communication failed)
[E402] hand faulted (stop not confirmed)
```

- Cause: the SDK sent a stop, but communication failed and the SDK could not confirm the stop within 1000 ms. The second line is the critical line that the log gets at the same moment
- State: the hand becomes `Faulted`, with `402` in the `error_code` field. The `issue` of each unconfirmed actuator is `StopUnconfirmed`
- If `stop()` failed: it throws the message above. Restore communication, then call `clear_fault()`. If you cannot restore it right away, power the robot hand off
- If `disconnect()` failed: the connection closes and the `lifecycle` value becomes `Disconnected`, then `disconnect()` throws the same message, starting with `cannot disconnect hand`
- If `run()` or `home()` failed and the SDK could not confirm the stop it sent: `, then stop not confirmed (CAN communication failed)` follows the original failure message, and the code is E402

```text
[E403] communication lost (no <frames>)
```

- Cause: the control and communication loop did not receive one of the actuator frames for 100 ms and set the `lifecycle` value to `Faulted`. This happens in both `Connected` and `Running`. `<frames>` gives the name and CAN ID of each frame that stopped. When the tactile safety policy is `StrictSafe`, the same line appears when tactile frames stop in `Running`
- State: `Faulted`, with `403` in the `error_code` field
- Fix: restore communication, then call `clear_fault()`

When `, last RX error: conflicting command` follows `no <frames>` in the log line, another program sent
commands to the same robot hand at some point after the connection. Stop that program, then call
`clear_fault()`.

```text
[E403] cannot <action>: tactile frames lost (<frames>)
```

- Cause: `run()` or `home()` was called in `TactileIncluded` with the tactile safety policy `Safe` or `StrictSafe`, while tactile frames had stopped
- State: the call changes nothing, and the hand stays `Connected`
- Fix: check the tactile sensor connection, then call again. To run without tactile frames, set `tactile_safety_policy` to `LooseSafe`

```text
[E404] CAN TX failed (errno <number>: <text>)
```

- Cause: sending failed, and the control loop set the `lifecycle` value to `Faulted`. `(errno …)` is the error that the OS returned, and it can be missing
- State: `Faulted`, with `404` in the `error_code` field. From then on the SDK sends nothing to the robot hand
- Fix: restore communication, then call `clear_fault()`

## 6. E5xx Actuator

E5xx codes come when communication is working but an actuator does not respond, reports an error, or could not
finish the request. Check the `issue` and `actuator_error_code` of each actuator in the `actuator_health`
field of [`get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics)
([13.9 Actuator error codes and issues](#9-actuator-error-codes-and-issues)), then make the call listed
under each code again.

---

```text
[E501] cannot <action>: actuators not responding (<list>)
```

- Cause: `run()`, `home()` or `clear_fault()` was called, and some actuator has not sent any data even 1 second after the connection. `<list>` is the indices of those actuators, and their `issue` is `NoResponse`
- State: the call changes nothing. When `clear_fault()` fails in `Faulted`, the hand stays `Faulted` with this code as the cause
- Fix: if the robot hand was just powered on, wait a moment and call again. To run without a broken actuator, put its actuator index in the `disabled_actuators` field of [`HandConfig`](07_cpp_api_reference/types_config.md#handconfig) and create the hand again

```text
[E502] cannot <action>: actuator errors (<list>)
```

- Cause: `run()` or `home()` was called, and some actuator reports an error that the `actuator_safety_policy` field does not allow ([`SafetyPolicy`](07_cpp_api_reference/types_config.md#enum-safetypolicy)). `<list>` is actuator indices and error names
- State: the call changes nothing, and the hand stays `Connected`
- Fix: fix the cause, clear the errors with `clear_fault()`, and call again

```text
[E503] cannot run hand: actuators did not reach operation enabled within 4000 ms
```

- Cause: not every actuator without an error was enabled within 4000 ms. The `issue` of each actuator that was not enabled is `EnableTimeout`
- State: the SDK confirms the stop, and the hand becomes `Connected`
- Fix: call [`run()`](07_cpp_api_reference/hand.md#handrun) again

```text
[E504] homing failed at (<k>/6) <step>: <reason> (actuators <list>)
[E504] cannot home hand: homing failed at (<k>/6) <step> (actuators <list>)
```

- Cause: homing could not finish one of its steps. The first line is a warn-level log line, and the second is the exception. `<list>` is the indices of the failed actuators, and their `issue` records the failed step (table below)
- State: the `homing_state` value becomes `Failed`, and the hand becomes `Connected` after the SDK confirms the stop. When `auto_home` is `true`, `run()` also throws this message
- Fix: fix the cause, then call [`home()`](07_cpp_api_reference/hand.md#handhome) again. Put an actuator that does not respond in the `disabled_actuators` field and create the hand again

| `<step>` | `<reason>` | `issue` |
|---|---|---|
| `(1/6) Enable` | `actuators did not reach operation enabled` | `HomingEnableTimeout` |
| `(2/6) Disable` | `actuators did not leave operation enabled` | `HomingDisableTimeout` |
| `(3/6) ReEnable` | `actuators did not re-enable with the homing flag cleared` | `HomingReEnableTimeout` |
| `(6/6) SetHome` | `actuators reported a homing error` | `HomingSetHomeError` |
| `(6/6) SetHome` | `actuators did not finish setting home` | `HomingSetHomeTimeout` |

```text
[E505] cannot stop hand: actuators did not stop within 1000 ms
[E505] hand faulted (stop timed out)
```

- Cause: communication is working, but the actuators did not stop within 1000 ms. The second line is the critical line that the log gets at the same moment
- State: the hand becomes `Faulted`, with `505` in the `error_code` field. The `issue` of each unconfirmed actuator is `StopUnconfirmed`
- If `stop()` failed: it throws the message above. Call `clear_fault()` or power the robot hand off
- If `disconnect()` failed: the connection closes and the `lifecycle` value becomes `Disconnected`, then `disconnect()` throws the same message, starting with `cannot disconnect hand`
- If `run()` or `home()` failed, the SDK sent a stop, and the actuators did not stop within 1000 ms: `, then actuators did not stop within 1000 ms` follows the original failure message, and the code is E505

> [!WARNING]
> When a call ends without the stop confirmed, the robot hand can keep holding the last command.

```text
[E506] actuator errors not cleared in time, <n> actuator(s):
actuator <index> <error> for <ms> ms
```

- Cause: in `Running`, an actuator reported an error or lost its enable without an error, and within the time limit the error was not cleared and the actuator was not enabled again. The time limit is 100 ms, except 1000 ms for `UnderVoltageError` when the actuator safety policy is `Safe`. Under the critical line, one line follows for each actuator whose error was not cleared
- State: `Faulted`, with `506` in the `error_code` field. The `issue` of those actuators is `ErrorClearFailed`
- Fix: fix the cause, then call `clear_fault()`

```text
[E506] cannot clear fault: actuator errors not cleared (<list>)
```

- Cause: `clear_fault()` could not clear the actuator errors within 1 second. When only errors that the actuator safety policy allows remain, it writes a warn line and succeeds
- State: when called in `Connected`, the hand stays `Connected`. When called in `Faulted`, it stays `Faulted` with this code as the cause. The `issue` of the remaining actuators is `ErrorClearFailed`
- Fix: fix the cause of the errors, then call `clear_fault()` again

```text
[E507] actuator error limit reached (3 of 3), <n> actuator(s) in error:
actuator <index> <error>
```

- Cause: in `Running`, the counted actuator errors reached 3 in the current run. Each newly reported error, and each loss of enable without an error (`EnableLost`), counts as 1. When the `actuator_safety_policy` field is `Safe`, `UnderVoltageError` does not count
- State: `Faulted`, with `507` in the `error_code` field. The `issue` of each actuator in error at the moment of the 3rd error is `ErrorLimitReached`
- Fix: fix the cause, then call `clear_fault()`. The count starts from 0 each time `run()` or `home()` starts a run

## 7. E6xx Control and communication loop

```text
[E601] cannot connect hand: failed to start SDK threads (<reason>)
```

- Cause: the SDK could not create its threads. `<reason>` is the error that the OS returned
- If `connect()` failed: the `lifecycle` value stays `Disconnected`
- If `clear_fault()` failed: the message starts with `cannot clear fault`, and the `lifecycle` value stays `Faulted` with this code as the cause
- Fix: check the thread and memory limits of the process, then call the failed function again

```text
[E602] control loop terminated, stop sent without confirmation (<reason>)
```

- Cause: the control and communication loop ended with an exception. This is an SDK internal error
- State: `Faulted`, with `602` in the `error_code` field. The SDK sends a stop but cannot confirm it
- Fix: call `clear_fault()`

## 8. E9xx Unexpected errors

```text
[E901] cannot <action>: unexpected failure (<detail>)
```

- Cause: an unclassified exception. This is an SDK internal error. `<action>` is the call that failed and `<detail>` is the content of the exception. When the content is unknown, it reads `unknown exception`
- State: the `set_*()` functions and `reset_tactile_bias()` return `false` and leave this message in the log at the warn level

```text
[E902] cannot <action>: <reason>
```

- Cause: an SDK internal state is not what the SDK expects. This is an SDK internal error. In a `Faulted` state with no recorded cause, `<reason>` is `hand faulted` without parentheses

## 9. Actuator error codes and issues

The `actuator_health` field of [`get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics)
holds the `issue` and `actuator_error_code` fields for each actuator. An example that scans the whole array is in
[6.8.1 Actuator errors](06_cpp_usage_guide.md#81-actuator-errors).

### 9.1 Actuator error codes

The value of the `actuator_error_code` field is an
[`ActuatorErrorCode`](07_cpp_api_reference/types_diagnostics.md#enum-actuatorerrorcode) enum, and `None`
means that actuator has no error. When an error appears, the SDK writes an
`actuator <index> <name> (0x<code>)` warn line.

| Value | Code |
|---|---|
| `OverVoltageError` · `UnderVoltageError` | `0x3210` · `0x3220` |
| `OverCurrentError` · `OverLoadError` | `0x2310` · `0xFF02` |
| `OverTemperatureError` | `0x4210` |
| `CurrentDetectionError` | `0x5210` |
| `FollowingError` · `SpeedError` | `0x8611` · `0x7310` |
| `CommunicationError` | `0x7500` |
| `HallSensorError` | `0xFF01` |
| `PositiveLimitSwitchError` · `NegativeLimitSwitchError` | `0xFF03` · `0xFF04` |
| `EmergencySwitchError` · `Sto1Error` · `Sto2Error` | `0xFF05` · `0xFF06` · `0xFF07` |
| `SerialEncoderChannelAError` · `SerialEncoderChannelBError` | `0xFF24` · `0xFF26` |
| `SerialEncoderChannelADisconnectedError` · `SerialEncoderChannelBDisconnectedError` | `0xFF25` · `0xFF27` |
| A value not in the table | The code that the actuator sent comes through unchanged. `to_string()` returns `"Unknown"`, and the log line shows `Unknown (0x<code>)` |

### 9.2 Actuator issues

The `issue` field is the problem that the SDK recorded for that actuator. The value is an
[`ActuatorIssue`](07_cpp_api_reference/types_diagnostics.md#enum-actuatorissue) enum.

| Value | When the SDK records it | Code |
|---|---|---|
| `NoResponse` | The actuator has not sent any data even 1 second after the connection | [E501](#6-e5xx-actuator) |
| `EnableTimeout` | `run()` could not enable the actuator within 4000 ms | [E503](#6-e5xx-actuator) |
| `ErrorLimitReached` | The actuator was in error at the moment the error count of the run reached the limit | [E507](#6-e5xx-actuator) |
| `StopUnconfirmed` | The actuator did not confirm the stop | [E402](#5-e4xx-communication) · [E505](#6-e5xx-actuator) |
| `HomingEnableTimeout` · `HomingDisableTimeout` · `HomingReEnableTimeout` | Homing step 1, 2 or 3 did not finish within the time limit | [E504](#6-e5xx-actuator) |
| `HomingSetHomeError` · `HomingSetHomeTimeout` | The actuator reported an error in homing step 6, or did not finish that step within the time limit | [E504](#6-e5xx-actuator) |
| `ErrorClearFailed` | The error was not cleared within the time limit in `Running`, or `clear_fault()` could not clear it | [E506](#6-e5xx-actuator) |
