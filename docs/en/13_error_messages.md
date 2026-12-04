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
[<side>] [E<code>] cannot <action>: <reason> (<detail>)    the what() of an exception
[<side>] [E<code>] <event> (<detail>)                      an event that appears in the log only
```

- The messages under each code below leave out `[<side>]` and start from the code.
- Each code lists its cause, state and fix. Where they differ per function, they are split, as in "If `stop()` failed".
- `destroy()` does not throw even when it cannot confirm the stop. It writes the same message to the log instead.

When you find the same code in the log file, the values that help you judge the cause are next to it.

- The critical line of the event that made the hand `Faulted` ends with a Diagnostics table. The table
  holds `alert`, `lifecycle`, the actuator errors counted in the current run, the enable, issue and error
  code of each actuator, and the receive interval of each CAN frame.
- For a failure whose cause lies outside the application code, such as CAN setup, communication or an
  actuator (E3xx or above), the SDK writes the words of the exception to the log file at the debug level,
  followed by the Diagnostics table at the moment of the failure. A failure from a wrong argument or call
  order (E1xx, E2xx) is not written.
  - A failure that received no frame at all from the robot hand leaves the words only.
  - When the failed call made the hand `Faulted`, the critical line above stands in for this record.

Where the log file is and how to read the table are in [8.5 Log record](08_cpp_logging.md#5-log-record).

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

When the `lifecycle` value is `Faulted`, only [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault)
and [`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect) are allowed. The SDK rejects any other
call with the code of the event that made the hand `Faulted`.

```text
[E<code>] cannot <action>: hand faulted (<event>)
```

- Cause: a function other than `clear_fault()` or `disconnect()` was called in `Faulted`. The code and the text in parentheses name the event that made the hand `Faulted`. The `error_code` field of [`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics) holds the same code
- State: stays `Faulted`
- Fix: follow the fix for that code, then call `clear_fault()`

| `<event>` | Code |
|---|---|
| `quick stop not confirmed` | [E402](#5-e4xx-communication) |
| `communication lost` | [E403](#5-e4xx-communication) |
| `CAN TX failed` | [E404](#5-e4xx-communication) |
| `quick stop timed out` | [E505](#6-e5xx-actuator) |
| `actuator errors not cleared: <list>` | [E506](#6-e5xx-actuator) |
| `actuator error limit reached: <list>` | [E507](#6-e5xx-actuator) |
| `control loop terminated` | [E602](#7-e6xx-control-and-communication-loop) |
| `fault clear failed` | The code of the failed `clear_fault()` (E3xx, E401, E501 and so on) |

`<list>` is actuator indices and error names joined by commas, as in `2 OverCurrentError`. When no cause
was recorded for `Faulted`, the SDK rejects calls with E902 and `hand faulted` without parentheses. This
is an SDK internal error.

## 2. E1xx Arguments and settings

A call that throws a code in this range changes nothing. Fix the value and call again.

- The [`HandConfig`](07_cpp_api_reference/types_config.md#handconfig) constructor throws the E101 to E103 that start with `cannot create HandConfig`, and these do not appear in the log.
- The SDK does not apply a command of the right length with a wrong value. It throws no exception and keeps sending the
  previous command ([6.5.2.2 Rejected by value](06_cpp_usage_guide.md#522-rejected-by-value)).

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

- Cause: the `hand_model` value is outside the enum. The lines come, in order, from the `HandConfig` constructor, [`create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate) given a `HandConfig` whose `hand_model` field was changed after the constructor, [`get_description()`](07_cpp_api_reference/types_description.md#get_description) and the [kinematics functions](07_cpp_api_reference/hand_kinematics.md)
- Fix: convert a string with [`parse_hand_model()`](07_cpp_api_reference/types_description.md#parse_hand_model)

```text
[E104] cannot <action>: connection mode is tactile only
```

- Cause: [`run()`](07_cpp_api_reference/hand.md#handrun) or [`home()`](07_cpp_api_reference/hand.md#handhome) was called on a hand whose `connection_mode` field is `ConnectionMode::TactileOnly`. `TactileOnly` reads tactile frames only and does not control the actuators
- Fix: to control the actuators, create the hand again with a `HandConfig` whose [`ConnectionMode`](07_cpp_api_reference/types_config.md#enum-connectionmode) is `HandAndTactile` or `HandOnly`

```text
[E105] cannot set max effort: limit contains NaN/Inf
```

- Cause: the argument of [`set_max_effort()`](07_cpp_api_reference/hand.md#handset_max_effort) holds a NaN or Inf. The SDK does not reject values outside the range but clamps them to `[0, 2000]`

```text
[E106] cannot set controller config: joint position cutoff_freq and deadband must be finite and >= 0
```

- Cause: one of the two values of [`JointPositionConfig`](07_cpp_api_reference/types_config.md#jointpositionconfig) is non-finite or negative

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

- Cause: the length of the array passed in differs from the length of the robot hand's model. `<n>` is the number of values passed, `<count>` is the value of the [`HandDescription`](07_cpp_api_reference/types_description.md#handdescription) field in the table below, and an empty vector also gets this code. For example, `cannot set command: target has 21 values, expected 16` means that the 21 joints that [`fk_actuator_to_joint()`](07_cpp_api_reference/hand_kinematics.md#fk_actuator_to_joint) returned went into the `target` field of a joint command as they were
- State: [`set_command()`](07_cpp_api_reference/hand.md#handset_command) checks the length first in any lifecycle state and throws this code, keeps sending the previous command, and does not increase the `rejected_command_count` field. The settings functions keep the previous values, and the kinematics functions leave the argument that receives the result unchanged
- Fix: make the array the length that [`Hand::get_description()`](07_cpp_api_reference/hand.md#handget_description) returns. A command made as in `JointPositionCommand command(hand.get_description());` has the right length

| Message | Array | `<count>` |
|---|---|---|
| `cannot set command` | `target` of a joint command | `active_joint_count` |
| `cannot set command` | `target` of an actuator command | `actuator_count` |
| `cannot clamp command` | `target` of a joint command whose `clamp(description)` was called | `active_joint_count` |
| `cannot set max effort` | `limit` passed to `set_max_effort()` | `actuator_count` |
| `cannot set controller config` | `stiffness` of `JointImpedanceConfig` | `active_joint_count` |
| `cannot compute kinematics: encoder` | `encoder` passed to `fk_actuator_to_joint()` | `actuator_count` |
| `cannot compute kinematics: active_joint` | `active_joint` passed to `ik_joint_to_actuator()` | `active_joint_count` |

```text
[E110] cannot read tactile: <area> has <size> taxels, asked for <index>
```

- Cause: a value was read from an area taken out of [`TactileState`](07_cpp_api_reference/types_state.md#tactilestate) with an index at or past the area's taxel count. `<area>` is the [`TactileArea`](07_cpp_api_reference/types_description.md#enum-tactilearea) name and `<size>` is the taxel count of that area. An area that the robot hand does not have has 0 taxels, so any index gets this code
- Fix: keep the index below the `size()` of that area, or read every value of the area with a range-based for loop

## 3. E2xx Call order

The current state does not allow the call. Except for E203, the call changes nothing. Check the current
lifecycle with [`get_lifecycle()`](07_cpp_api_reference/hand.md#handget_lifecycle), and see the table in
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

- Cause: another thread called `stop()` or `disconnect()`, or destroyed the hand, while `connect()`, `clear_fault()`, `run()` or `home()` was waiting. `<call>` is the call that interrupted it: `stop()`, `disconnect()` or `destroy()`. When `auto_home` is `true`, `run()` also throws this message, starting with `cannot home hand`
- If `connect()` was interrupted: the `lifecycle` value is `Disconnected`
- If `clear_fault()` was interrupted: `Connected` when called from `Connected`, `Faulted` with this number as the cause when called from `Faulted`
- If `run()` or `home()` was interrupted: the SDK confirms the quick stop, and the hand becomes `Connected`
- Fix: after the interrupting call finishes, call the same function again if you need to

```text
[E204] cannot set command: not running
```

- Cause: `set_command()` was called in `Connected`, or before `run()` confirmed the enable
- Fix: send it again after `run()` succeeds

```text
[E205] cannot set command: not homed
```

- Cause: a command other than [`Idle`](07_cpp_api_reference/types_command.md#idle) was sent before homing succeeded
- Fix: send it again after `home()` succeeds

```text
[E206] cannot clear fault: running
```

- Cause: `clear_fault()` was called in `Running`
- Fix: call it after `stop()` makes the hand `Connected`

```text
[E207] cannot use hand: hand is destroyed
```

- Cause: a destroyed hand was called. [`destroy()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy) or `destroy_all()` has already finished or is running on another thread, or the manager was destroyed before the handle
- Fix: do not use a destroyed handle. Create a new one with [`create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate) if you need one, and destroy the manager after its handles

## 4. E3xx CAN setup

These come when `connect()`, or `clear_fault()` called in `Faulted`, could not open the CAN interface. Fix
the cause and call the failed function again.

- If `connect()` failed: the `lifecycle` value stays `Disconnected`.
- If `clear_fault()` failed: the hand stays `Faulted` with this code as the cause, and the message starts
  with `cannot clear fault`.

---

```text
[E301] cannot connect hand: CAN interface '<name>' not found
```

- Cause: no network interface has that name. The name is wrong, or the CAN adapter is not connected
- Fix: check the name with `ip link` and match the `interface_name` of [`HandConfig`](07_cpp_api_reference/types_config.md#handconfig) to it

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

- Cause: the interface could not be opened for a reason other than the ones above. `<reason>` is the error description that the OS returned
- Fix: bring the interface `up` again as in [CAN FD setup](04_can_fd_setup.md#1-bring-up-the-interface)

```text
[E307] cannot connect hand: another master is commanding this hand on <name>
```

- Cause: another program is sending commands to this robot hand. It can be a program on the same computer or on another computer connected to the same CAN bus
- Fix: stop the other program and call the failed function again

## 5. E4xx Communication

A code in this range means that communication between the PC and the robot hand has broken. Check the
following first.

1. The robot hand is powered on
2. The CAN cable is connected
3. The interface is set to CAN FD (`<FD>`), checked with the command in [4.1.4 Verify the link](04_can_fd_setup.md#14-verify-the-link). If not, bring it `up` again as in [4.1.3 Bring up that interface](04_can_fd_setup.md#13-bring-up-that-interface)
4. `interface_name` and `hand_side` match the robot hand actually connected. The SDK receives frames only from the side that `hand_side` sets

After you restore communication, make the call listed under each code again.

> [!WARNING]
> While communication is broken, the SDK cannot send a quick stop. If the robot hand is powered on, the
> actuators hold the last command that they received.

---

```text
[E401] cannot connect hand: no data received from <name> within 10 s
[E401] cannot connect hand: no <frames> frames from <name> within 10 s
```

- Cause: `connect()` did not receive the frames it needs within 10 seconds. The first line is for when no frame of this robot hand arrived at all, and the second is for when only some frames arrived, with `<frames>` naming the frames that did not arrive. While it waits, a `waiting for the hand on <name> (<n> s)` line appears every second at the info level
- The [`ConnectionMode`](07_cpp_api_reference/types_config.md#enum-connectionmode) and the tactile safety policy decide which frames are needed. With the defaults (`HandAndTactile`, `Safe`), all 4 actuator frames and all 8 tactile frames must arrive
- If `connect()` failed: the `lifecycle` value stays `Disconnected`. Fix the cause, then call `connect()` again
- If `clear_fault()` failed: the message starts with `cannot clear fault`, and the `lifecycle` value stays `Faulted` with this code as the cause. Call `clear_fault()` again
- For a robot hand without tactile sensors, or with them turned off: set `connection_mode` to `HandOnly`, or set `tactile_safety_policy` to `LooseSafe`

```text
[E402] cannot stop hand: quick stop not confirmed (CAN communication failed)
[E402] hand faulted (quick stop not confirmed)
```

- Cause: the SDK sent a quick stop, but communication failed and the SDK could not confirm the stop within 1000 ms. The second line is the critical line that the log gets at the same moment
- State: the hand becomes `Faulted`, with `402` in the `error_code` field. The `issue` of each unconfirmed actuator is `StopUnconfirmed`
- If `stop()` failed: it throws the message above. Restore communication, then call `clear_fault()`. If you cannot restore it right away, power the robot hand off
- If `disconnect()` failed: the connection closes and the `lifecycle` value becomes `Disconnected`, then `disconnect()` throws the same message, starting with `cannot disconnect hand`
- If `run()` or `home()` failed and this happened while the SDK was stopping the hand: `, then quick stop not confirmed (CAN communication failed)` follows the original failure message, and the code is E402

```text
[E403] communication lost (no <frames>)
```

- Cause: the control and communication loop did not receive one of the actuator frames for 100 ms and set the `lifecycle` value to `Faulted`. This happens in both `Connected` and `Running`. `<frames>` names the frames that stopped. When the tactile safety policy is `StrictSafe`, the same line appears when tactile frames stop in `Running`
- State: `Faulted`, with `403` in the `error_code` field. When actuator frames stopped while the robot hand is powered on, the SDK sends nothing to the robot hand
- Fix: restore communication, then call `clear_fault()`

When `, last RX error: conflicting command` follows `no <frames>` in the log line, another program sent
commands to the same robot hand at some point after the connection. There is no guarantee that it caused
this loss. Stop the other program, then call `clear_fault()`.

```text
[E403] cannot <action>: tactile frames lost (<frames>)
```

- Cause: `run()` or `home()` was called in `HandAndTactile` with the tactile safety policy `Safe` or `StrictSafe`, while tactile frames had stopped
- State: the call changes nothing, and the hand stays `Connected`
- Fix: check the tactile sensor connection, then call again. To run without tactile frames, set `tactile_safety_policy` to `LooseSafe`

```text
[E404] CAN TX failed (errno <number>: <text>)
```

- Cause: sending failed, and the control loop set the `lifecycle` value to `Faulted`. `(errno …)` is the error that the OS returned, and it can be missing. The SDK does not count a send queue that is full for a moment as a failure
- State: `Faulted`, with `404` in the `error_code` field. From then on the SDK sends nothing to the robot hand
- Fix: restore communication, then call `clear_fault()`

## 6. E5xx Actuator

These come when communication is working but an actuator does not respond, reports an error, or could not
finish the request. Check the `issue` and `actuator_error_code` of each actuator in the `actuator_health`
field of [`get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics)
([13.9 Actuator error codes and issues](#9-actuator-error-codes-and-issues)), then make the call listed
under each code again.

---

```text
[E501] cannot <action>: actuators not responding (<list>)
```

- Cause: `run()`, `home()` or `clear_fault()` was called, and some actuator has not sent any data even 1 second after the connection. `<list>` is actuator indices joined by commas, and the `issue` of those actuators is `NoResponse`. 1 second after the connection, the same actuators also appear in an `actuators not responding or still booting: <list>` warn line
- State: the call changes nothing. When `clear_fault()` fails in `Faulted`, the hand stays `Faulted` with this code as the cause
- Fix: if the robot hand was just powered on, wait a moment and call again. To run without a broken actuator, put it in the `disabled_actuators` field of [`HandConfig`](07_cpp_api_reference/types_config.md#handconfig) and create the hand again

```text
[E502] cannot <action>: actuator errors (<list>)
```

- Cause: `run()` or `home()` was called, and some actuator reports an error that the hand safety policy does not allow. `<list>` is indices and error names joined by commas, as in `2 OverCurrentError`. `LooseSafe` allows every error, `Safe` allows only `UnderVoltageError`, and `StrictSafe` allows none
- State: the call changes nothing, and the hand stays `Connected`
- Fix: fix the cause, clear the errors with `clear_fault()`, and call again

```text
[E503] cannot run hand: actuators did not reach operation enabled within 4000 ms
```

- Cause: not every actuator without an error was enabled within 4000 ms. The `issue` of each actuator that was not enabled is `EnableTimeout`
- State: the SDK confirms the quick stop, and the hand becomes `Connected`
- Fix: call [`run()`](07_cpp_api_reference/hand.md#handrun) again

```text
[E504] homing failed at (<k>/6) <step>: <reason> (actuators <list>)
[E504] cannot home hand: homing failed at (<k>/6) <step> (actuators <list>)
```

- Cause: homing could not finish one of its steps. The first line is a warn-level log line, and the second is the exception. `<list>` is the indices of the failed actuators, and their `issue` records the failed step (table below)
- State: the `homing_state` value becomes `Failed`, and the hand becomes `Connected` after the SDK confirms the quick stop. When `auto_home` is `true`, `run()` also throws this message
- Fix: fix the cause, then call [`home()`](07_cpp_api_reference/hand.md#handhome) again

| `<step>` | `<reason>` | `issue` |
|---|---|---|
| `(1/6) Enable` | `actuators did not reach operation enabled` | `HomingEnableTimeout` |
| `(2/6) Disable` | `actuators did not leave operation enabled` | `HomingDisableTimeout` |
| `(3/6) ReEnable` | `actuators did not re-enable with the homing flag cleared` | `HomingReEnableTimeout` |
| `(6/6) SetHome` | `actuators reported a homing error` | `HomingSetHomeError` |
| `(6/6) SetHome` | `actuators did not finish setting home` | `HomingSetHomeTimeout` |

Every actuator that is not in the `disabled_actuators` field must be enabled in the `(1/6) Enable` step.
An actuator that does not respond makes that step fail, so put a broken actuator in the
`disabled_actuators` field.

```text
[E505] cannot stop hand: actuators did not reach quick stop within 1000 ms
[E505] hand faulted (quick stop timed out)
```

- Cause: communication is working, but the actuators did not reach quick stop within 1000 ms. The second line is the critical line that the log gets at the same moment
- State: the hand becomes `Faulted`, with `505` in the `error_code` field. The `issue` of each unconfirmed actuator is `StopUnconfirmed`
- If `stop()` failed: it throws the message above. Call `clear_fault()` or power the robot hand off
- If `disconnect()` failed: the connection closes and the `lifecycle` value becomes `Disconnected`, then `disconnect()` throws the same message, starting with `cannot disconnect hand`
- If `run()` or `home()` failed and this happened while the SDK was stopping the hand: `, then actuators did not reach quick stop within 1000 ms` follows the original failure message, and the code is E505

> [!WARNING]
> When a call ends without the quick stop confirmed, the robot hand can keep holding the last command.

```text
[E506] actuator errors not cleared in time, <n> actuator(s):
actuator <index> <error> for <ms> ms
```

- Cause: in `Running`, an actuator reported an error or lost its enable without an error, and within the time limit the error was not cleared and the actuator was not enabled again. The time limit is 100 ms, except 1000 ms for `UnderVoltageError` when the hand safety policy is `Safe`. Under the critical line, one line follows for each such actuator
- State: `Faulted`, with `506` in the `error_code` field. The `issue` of those actuators is `ErrorClearFailed`
- Fix: fix the cause, then call `clear_fault()`. When the hand safety policy is `LooseSafe`, there is no time limit

```text
[E506] cannot clear fault: actuator errors not cleared (<list>)
```

- Cause: `clear_fault()` could not clear the actuator errors within 1 second. When only errors that the hand safety policy allows remain, it writes a warn line and succeeds
- State: when called in `Connected`, the hand stays `Connected`. When called in `Faulted`, it stays `Faulted` with this code as the cause. The `issue` of the remaining actuators is `ErrorClearFailed`
- Fix: fix the cause of the errors, then call `clear_fault()` again

```text
[E507] actuator error limit reached (3 of 3), <n> actuator(s) in error:
actuator <index> <error>
```

- Cause: in `Running`, the counted actuator errors reached 3 in the current run. Each newly reported error, and each loss of enable without an error (`EnableLost`), counts as 1. When the hand safety policy is `Safe`, `UnderVoltageError` does not count, and when it is `LooseSafe`, nothing counts. Earlier errors appear as warn lines such as `actuator 2 OverCurrentError (0x2310), 1 of 3`
- State: `Faulted`, with `507` in the `error_code` field. The `issue` of each actuator in error at that moment is `ErrorLimitReached`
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
[E602] control loop terminated, quick stop sent without confirmation (<reason>)
```

- Cause: the control and communication loop ended with an exception. This is an SDK internal error
- State: `Faulted`, with `602` in the `error_code` field. The SDK sends a quick stop but cannot confirm it
- Fix: call `clear_fault()`

## 8. E9xx Unexpected errors

```text
[E901] cannot <action>: unexpected failure (<detail>)
```

- Cause: an unclassified exception. This is an SDK internal error. `<action>` is the call that failed and `<detail>` is the content of the exception. When the content is unknown, it reads `unknown exception`

```text
[E902] cannot <action>: <reason>
```

- Cause: an SDK internal state is not what the SDK expects. This is an SDK internal error. Examples of `<reason>` are `CAN transport already open on '<name>'`, `the link did not settle` and `the stop was neither confirmed nor timed out`. In a `Faulted` with no recorded cause, it is `hand faulted` without parentheses

## 9. Actuator error codes and issues

The `actuator_health` field of [`get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics)
holds the `enabled`, `issue` and `actuator_error_code` fields for each actuator. The values stay there even
when nothing is thrown, so record them as well. An example that scans the whole array is in
[6.8.1 Actuator errors](06_cpp_usage_guide.md#81-actuator-errors).

### 9.1 Actuator error codes

The `actuator_error_code` field is the error that the actuator reported by itself. The value is an
[`ActuatorErrorCode`](07_cpp_api_reference/types_diagnostics.md#enum-actuatorerrorcode) enum, and `None`
means that actuator has no error. When an error appears, the SDK writes an
`actuator <index> <name> (0x<code>)` warn line, and when the error clears, an
`actuator <index> error cleared` info line.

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
[`ActuatorIssue`](07_cpp_api_reference/types_diagnostics.md#enum-actuatorissue) enum, and `connect()`,
`run()`, `home()` and `clear_fault()` reset it to `None` when they start. Only `NoResponse` stays as long
as that condition lasts.

| Value | When the SDK records it | Code |
|---|---|---|
| `NoResponse` | The actuator has not sent any data even 1 second after the connection | [E501](#6-e5xx-actuator) |
| `EnableTimeout` | `run()` could not enable the actuator within 4000 ms | [E503](#6-e5xx-actuator) |
| `ErrorLimitReached` | The actuator was in error at the moment the error count of the run reached the limit | [E507](#6-e5xx-actuator) |
| `StopUnconfirmed` | The actuator did not confirm the quick stop | [E402](#5-e4xx-communication) · [E505](#6-e5xx-actuator) |
| `HomingEnableTimeout` · `HomingDisableTimeout` · `HomingReEnableTimeout` | Homing step 1, 2 or 3 did not finish within the time limit | [E504](#6-e5xx-actuator) |
| `HomingSetHomeError` · `HomingSetHomeTimeout` | The actuator reported an error in homing step 6, or did not finish that step within the time limit | [E504](#6-e5xx-actuator) |
| `ErrorClearFailed` | The error was not cleared within the time limit in `Running`, or `clear_fault()` could not clear it | [E506](#6-e5xx-actuator) |
