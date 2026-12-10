[← AIDIN Hand Gen2 SDK](../../README.md) | English | [한국어](../ko/13_error_messages.md)

# Error messages and fixes

This document explains the cause and the fix for each error code (such as `E401`) that the SDK puts in exceptions and logs. The call order
is in [6. C++ usage guide](06_cpp_usage_guide.md), and the symbols and fields are in [7. C++ API reference](07_cpp_api_reference.md).
How to configure the sinks that output the log is in [8. C++ logging](08_cpp_logging.md).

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

The string that the `what()` function of the [`Exception`](07_cpp_api_reference/types_error.md#exception-class) class returns and the
error log that the SDK writes have the following format.

```text
[<side>] [E<code>] cannot <action>: <reason> (<detail>)    what() of an exception, the log line of a rejected set_*() call
[<side>] [E<code>] <event> (<detail>)                      an event that the SDK writes only to the log
```

- The messages for each error code in this document omit `[<side>]` and start at the error code.
- When a `set_*()` function or the `reset_tactile_bias()` function rejects a request, it returns `false`, and the SDK writes the same message to the log ([8.5 Log record](08_cpp_logging.md#5-log-record)).
- Each error code lists the cause, the state and the fix, and when the cases differ by function, they are split as in "when the `stop()` function fails".
- When the [`destroy()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy) function cannot confirm the stop, it does not throw an exception, and the SDK writes the same message to the log.

For an event that changed the lifecycle to `Faulted` and for a failure whose cause is outside the application code, the SDK also writes the Diagnostics table of the moment the
event happened to the log. Each row of the Diagnostics table is explained in [8.5 Log record](08_cpp_logging.md#5-log-record).

### 1.2 Code ranges

The hundreds digit of an error code shows where to look for the cause.

| Error code | Where to look |
|---|---|
| E1xx | The arguments that you passed to a function or the field values of the `HandConfig` struct |
| E2xx | The call order<br>A call that the current lifecycle does not allow |
| E3xx | The CAN setup of the PC<br>A failure to open the CAN interface |
| E4xx | Communication<br>Receiving of the robot hand data stopped or a transmit failed |
| E5xx | The actuators<br>No response, an error report, or a failure to reach the requested state |
| E6xx | The control and communication loop of the SDK |
| E9xx | Unexpected errors<br>SDK internal errors |

E3xx, E401, E403 and E404 are failures of the communication path, such as the cable, the power or the CAN interface. You can recover from them by fixing the cause and
retrying, so the [`can_reconnect()`](07_cpp_api_reference/types_error.md#can_reconnect-function) function returns `true`.

If the fix for an error code does not solve the problem or the same error repeats, contact us. For an error code whose cause says SDK internal error,
contact us right away.

### 1.3 Calls refused in Faulted

When the `lifecycle` field is `Faulted`, among the state transition functions you can call only the
[`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) and
[`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect) functions. The other state transition functions and the
[`set_command()`](07_cpp_api_reference/hand.md#handset_command),
[`set_tactile_bias()`](07_cpp_api_reference/hand.md#handset_tactile_bias) and
[`reset_tactile_bias()`](07_cpp_api_reference/hand.md#handreset_tactile_bias) functions fail with the error code of the event that changed the lifecycle to
`Faulted`. The state transition functions throw an exception, the `set_command()`, `set_tactile_bias()` and `reset_tactile_bias()` functions reject the
request and return `false`, and the SDK writes the same message to the log. The message has the following format.

```text
[E<code>] cannot <action>: hand faulted (<event>)
```

- Cause: `E<code>` and `<event>` are the event that changed the lifecycle of the robot hand to `Faulted`. The same error code is in the `error_code` field of the [`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics-struct) struct
- State: the `Faulted` state stays
- Fix: follow the fix of the `E<code>` error code and then call the `clear_fault()` function

| `<event>` | Error code |
|---|---|
| `another master commanding this hand` | [E307](#4-e3xx-can-setup) |
| `stop not confirmed` | [E402](#5-e4xx-communication) |
| `communication lost` | [E403](#5-e4xx-communication) |
| `CAN TX failed` | [E404](#5-e4xx-communication) |
| `stop timed out` | [E505](#6-e5xx-actuator) |
| `actuator errors not cleared` | [E506](#6-e5xx-actuator) |
| `actuator error limit reached` | [E507](#6-e5xx-actuator) |
| `control loop terminated` | [E602](#7-e6xx-control-and-communication-loop) |
| `fault clear failed` | The error code of the failed `clear_fault()` function (E3xx, E401, E501 and so on) |

In a `Faulted` state whose cause was not recorded, a call fails with E902 and `hand faulted` without parentheses. E902 is an SDK internal error.

## 2. E1xx Arguments and settings

A call that fails with E1xx does not change the state. Correct the argument value or the field value and call again.

- E101 to E103 that start with `cannot create HandConfig` are thrown by the constructor of the [`HandConfig`](07_cpp_api_reference/types_config.md#handconfig-struct) struct, and the SDK writes no log.
- E105 to E109, E112 and E113 that start with `cannot set` are the warning logs that the SDK writes when a `set_*()` function rejects a request.
  The `set_*()` functions reject the request and return `false` ([6.5.2.2 Rejected by value](06_cpp_usage_guide.md#522-rejected-by-value)).

---

```text
[E101] cannot create HandConfig: interface_name must not be empty
```

- Cause: the first argument of the constructor of the `HandConfig` struct is an empty string

```text
[E102] cannot create HandConfig: hand_side must be HandSide::Left or HandSide::Right
```

- Cause: the `hand_side` field value is outside the range of the `HandSide` enum

```text
[E103] cannot create HandConfig: hand_model must be HandModel::Gen2 or HandModel::Gen2B
[E103] cannot create hand: hand_model must be HandModel::Gen2 or HandModel::Gen2B
[E103] cannot get description: hand_model must be HandModel::Gen2 or HandModel::Gen2B
[E103] cannot compute kinematics: hand_model must be HandModel::Gen2 or HandModel::Gen2B
```

- Cause: the `hand_model` value that you passed to the constructor of the `HandConfig` struct, the [`create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate) function, the [`get_description()`](07_cpp_api_reference/types_description.md#get_description-function) function or the [kinematics functions](07_cpp_api_reference/hand_kinematics.md) is outside the range of the `HandModel` enum
- Fix: to convert a string to a `HandModel` value, use the [`parse_hand_model()`](07_cpp_api_reference/types_description.md#parse_hand_model-function) function

```text
[E104] cannot <action>: connection mode is tactile only
```

- Cause: you called the [`run()`](07_cpp_api_reference/hand.md#handrun) or [`home()`](07_cpp_api_reference/hand.md#handhome) function on a `Hand` object whose `connection_mode` field is `ConnectionMode::TactileOnly`
- Fix: to control the actuators, create the `Hand` object again with a `HandConfig` struct whose `connection_mode` field is `TactileIncluded` or `TactileExcluded` of the [`ConnectionMode`](07_cpp_api_reference/types_config.md#connectionmode-enum) enum

```text
[E105] cannot set max effort: limit contains NaN/Inf
```

- Cause: the value that you passed to the [`set_max_effort()`](07_cpp_api_reference/hand.md#handset_max_effort) function has a NaN or Inf. The SDK limits a value outside 0~2000 to `0` or `2000` and applies it

```text
[E106] cannot set controller config: joint position cutoff_freq and deadband must be finite and >= 0
```

- Cause: one of the `cutoff_freq` and `deadband` field values of the [`JointPositionConfig`](07_cpp_api_reference/types_config.md#jointpositionconfig-struct) struct is NaN, Inf or negative

```text
[E107] cannot set controller config: joint impedance stiffness must be finite and in [0, 1]
```

- Cause: the `stiffness` field of the [`JointImpedanceConfig`](07_cpp_api_reference/types_config.md#jointimpedanceconfig-struct) struct has a value that is NaN, Inf or outside 0~1

```text
[E108] cannot set controller config: joint impedance cutoff_freq must be finite and >= 0
```

- Cause: the `cutoff_freq` field value of the `JointImpedanceConfig` struct is NaN, Inf or negative

```text
[E109] cannot set command: target has <n> values, expected <count>
[E109] cannot clamp command: target has <n> values, expected <count>
[E109] cannot set max effort: limit has <n> values, expected <count>
[E109] cannot set controller config: stiffness has <n> values, expected <count>
[E109] cannot compute kinematics: <input> has <n> values, expected <count>
```

- Cause: the length of the array that you passed differs from `<count>`. An empty vector is also E109. `<count>` is the field value of the [`HandDescription`](07_cpp_api_reference/types_description.md#handdescription-struct) struct in the following table
- State: the [`set_command()`](07_cpp_api_reference/hand.md#handset_command) function and the setting functions reject the request and return `false`. When the `set_command()` function rejects a command with E109, the `rejected_command_count` field value does not increase. The `clamp()` function and the kinematics functions throw an E109 exception and do not write values into the output argument
- Fix: make the length of the array match the field value of the `HandDescription` struct that the [`Hand::get_description()`](07_cpp_api_reference/hand.md#handget_description) function returns. If you create the command object as in `JointPositionCommand command(hand.get_description());`, the length of the `target` field is correct

| Message | Array | `<count>` |
|---|---|---|
| `cannot set command` | The `target` of a joint command | `active_joint_count` |
| `cannot set command` | The `target` of an actuator command | `actuator_count` |
| `cannot clamp command` | The `target` of the joint command on which you called `clamp(description)` | `active_joint_count` |
| `cannot set max effort` | The `limit` that you passed to the `set_max_effort()` function | `actuator_count` |
| `cannot set controller config` | The `stiffness` of the `JointImpedanceConfig` struct | `active_joint_count` |
| `cannot compute kinematics: encoder` | The `encoder` that you passed to the [`fk_actuator_to_joint()`](07_cpp_api_reference/hand_kinematics.md#fk_actuator_to_joint-function) function | `actuator_count` |
| `cannot compute kinematics: active_joint` | The `active_joint` that you passed to the [`ik_joint_to_actuator()`](07_cpp_api_reference/hand_kinematics.md#ik_joint_to_actuator-function) function | `active_joint_count` |

```text
[E110] cannot read tactile: <area> has <size> taxels, asked for <index>
```

- Cause: you read a value from a [`TactileState`](07_cpp_api_reference/types_state.md#tactilestate-class) object with an index greater than or equal to the number of taxels of the tactile area. An area that the robot hand does not have has 0 taxels
- Fix: specify an index smaller than the value that the `size()` function of the tactile area returns

```text
[E111] cannot <action>: hand_model is <configured>, the hand reports <reported>
```

- Cause: the model that the robot hand reported differs from the `hand_model` field value of the `HandConfig` struct
- State: when the [`connect()`](07_cpp_api_reference/hand.md#handconnect) function fails, the SDK closes the connection and the lifecycle is `Disconnected`. When the [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) function that you called in the `Faulted` state fails, the `Faulted` state stays with E111 as the cause
- Fix: create the `Hand` object again with a `HandConfig` struct whose `hand_model` field is the model of the robot hand

```text
[E112] cannot set command: target contains NaN/Inf or a value out of range
```

- Cause: the `target` field of the command that you passed to the `set_command()` function has a NaN or Inf, or the `target` field of the [`ActuatorPositionCommand`](07_cpp_api_reference/types_command.md#actuatorpositioncommand-struct) struct has a value outside the `int32` range
- State: the `set_command()` function rejects the command and returns `false`, and the SDK keeps sending the last command. The `rejected_command_count` field of the [`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics-struct) struct increases by 1
- Fix: make the `target` field match the conditions in [Validation](07_cpp_api_reference/types_command.md#validation)

```text
[E113] cannot set workspace clamp: mode is not a WorkspaceClamp value
```

- Cause: you passed a value that the [`WorkspaceClamp`](07_cpp_api_reference/types_config.md#workspaceclamp-enum) enum does not define to the [`set_workspace_clamp()`](07_cpp_api_reference/hand.md#handset_workspace_clamp) function
- State: the `set_workspace_clamp()` function rejects the request and returns `false`
- Fix: pass `WorkspaceClamp::Nearest` or `WorkspaceClamp::PreserveFlexion`

## 3. E2xx Call order

E2xx means you called a function that you cannot call in the current lifecycle. A call that fails with E2xx does not change the state.
Check the current lifecycle with the [`get_lifecycle()`](07_cpp_api_reference/hand.md#handget_lifecycle) function, and the functions that you can call in each lifecycle are
in the table of [6.2.2 State transition calls](06_cpp_usage_guide.md#22-state-transition-calls).

---

```text
[E201] cannot connect hand: already connected
```

- Cause: you called the [`connect()`](07_cpp_api_reference/hand.md#handconnect) function in the `Running` state. In the `Connected` state, the `connect()` function returns immediately without a state transition
- Fix: to connect again, call the [`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect) function and then the `connect()` function

```text
[E202] cannot <action>: not connected
```

- Cause: you called the [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault), [`run()`](07_cpp_api_reference/hand.md#handrun), [`stop()`](07_cpp_api_reference/hand.md#handstop), [`home()`](07_cpp_api_reference/hand.md#handhome), [`set_command()`](07_cpp_api_reference/hand.md#handset_command), [`set_tactile_bias()`](07_cpp_api_reference/hand.md#handset_tactile_bias) or [`reset_tactile_bias()`](07_cpp_api_reference/hand.md#handreset_tactile_bias) function in the `Disconnected` state
- Fix: call the `connect()` function first

```text
[E204] cannot set command: not running
```

- Cause: you called the `set_command()` function in the `Connected` state, or before the `run()` function confirmed the enable
- State: the `set_command()` function rejects the command and returns `false`
- Fix: pass the command again after the `run()` function succeeds

```text
[E205] cannot set command: not homed
```

- Cause: you called the `set_command()` function before the `homing_state` field became `Succeeded`
- State: the `set_command()` function rejects the command and returns `false`
- Fix: pass the command again after the `home()` function succeeds

```text
[E206] cannot clear fault: running
```

- Cause: you called the `clear_fault()` function in the `Running` state
- Fix: change the lifecycle to `Connected` with the `stop()` function and then call the `clear_fault()` function

```text
[E207] cannot use hand: hand is destroyed
```

- Cause: you called a function of a `Hand` object that points at a destroyed `HandCore` object. This happens when the call of the [`destroy()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy) or [`destroy_all()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy_all) function has already ended or is in progress on another thread, and when the `HandManager` object was destroyed before the `Hand` object
- State: the `set_*()` functions and the `reset_tactile_bias()` function reject the request and return `false`. The other functions throw an E207 exception
- Fix: do not use a `Hand` object that points at a destroyed `HandCore` object. Create the `Hand` object again with the [`create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate) function, and destroy the `HandManager` object after the `Hand` object

## 4. E3xx CAN setup

E3xx means the [`connect()`](07_cpp_api_reference/hand.md#handconnect) function, or the
[`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) function that you called in the `Faulted` state, could not open the CAN interface. Fix
the cause and call the failed function again. E307 also happens during the [`run()`](07_cpp_api_reference/hand.md#handrun) and
[`home()`](07_cpp_api_reference/hand.md#handhome) function calls and while the SDK transmits commands.

- When the `connect()` function fails: the lifecycle is `Disconnected`.
- When the `clear_fault()` function fails: the `Faulted` state stays with the error code of the failure as the cause, and the message starts with `cannot clear fault`.

---

```text
[E301] cannot connect hand: CAN interface '<name>' not found
```

- Cause: there is no network interface named `<name>`. It happens when the interface name is wrong or the CAN adapter is not connected
- Fix: check the interface name with the `ip link` command and set the name you found in the `interface_name` field of the [`HandConfig`](07_cpp_api_reference/types_config.md#handconfig-struct) struct

```text
[E302] cannot connect hand: permission denied opening CAN socket on '<name>'
```

- Cause: the OS refused to open the CAN socket. Opening a CAN socket does not need root privileges, so the execution environment of the process (a container, or a security policy such as AppArmor or SELinux) refused it
- Fix: check whether the execution environment allows the CAN socket

```text
[E303] cannot connect hand: CAN not supported by the kernel
```

- Cause: the kernel could not load the CAN modules (`can`, `can_raw`)
- Fix: run `sudo modprobe can can_raw`. For a kernel that you built yourself, check `CONFIG_CAN` and `CONFIG_CAN_RAW` in [3.2.5 Configure the kernel](03_real_time_kernel_setup.md#25-configure-the-kernel)

```text
[E304] cannot connect hand: kernel or interface '<name>' is not configured for CAN-FD (CAN_RAW_FD_FRAMES)
```

- Cause: the kernel refused to set the CAN FD option (`CAN_RAW_FD_FRAMES`) of the CAN socket
- Fix: with the command in [4.1.4 Verify the link](04_can_fd_setup.md#14-verify-the-link), check that the interface is configured for CAN FD (`<FD>`)

```text
[E305] cannot connect hand: CAN interface '<name>' is down
```

- Cause: the CAN interface is in the DOWN state
- Fix: change the interface to the `up` state with the procedure in [4.1.3 Bring up that interface](04_can_fd_setup.md#13-bring-up-that-interface)

```text
[E306] cannot connect hand: CAN interface '<name>' could not be opened (<reason>)
```

- Cause: the SDK could not open the CAN interface for a reason other than E301 to E305. `<reason>` is the error description that the OS returned
- Fix: change the interface to the `up` state again with the procedure in [4.1 Bring up the interface](04_can_fd_setup.md#1-bring-up-the-interface)

```text
[E307] cannot connect hand: another master is commanding this hand on <name>
[E307] cannot run hand: another master is commanding this hand on <name>
[E307] cannot home hand: another master is commanding this hand on <name>
```

- Cause: another program is sending commands to the same robot hand. The other program can be a program on the same computer or a program on another computer connected to the same CAN bus. The `run()` and `home()` functions fail when they received a command of another program within 150 ms before the call
- State: the lifecycle is the lifecycle from before the call
- Fix: end the other program and call the failed function again

```text
[E307] hand faulted (another master commanding this hand)
```

- Cause: the SDK received a command of another program while it was sending commands to the robot hand (the `Running` state, homing, stop, and while the `clear_fault()` function runs). At the moment the lifecycle changes to `Faulted`, the SDK writes `hand faulted (another master commanding this hand)` as a critical log
- State: the lifecycle changes to `Faulted` and the `error_code` field value is `307`. The `home()`, [`stop()`](07_cpp_api_reference/hand.md#handstop) and `clear_fault()` functions that were waiting for a result at the time of the change throw an exception with a message that starts with the name of the action of the function, such as `cannot home hand: hand faulted (another master commanding this hand)`. The [`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect) function closes the connection, changes the lifecycle to `Disconnected`, and then throws an exception with the message `disconnected without stop confirmation: hand faulted (another master commanding this hand)`
- Fix: end the other program and call the `clear_fault()` function

## 5. E4xx Communication

E4xx means the communication between the PC and the robot hand was lost. First check the following.

1. Whether the power of the robot hand is on
2. Whether the CAN cable is connected
3. With the command in [4.1.4 Verify the link](04_can_fd_setup.md#14-verify-the-link), whether the interface is configured for CAN FD (`<FD>`). If it is not, change the interface to the `up` state again with the procedure in [4.1.3 Bring up that interface](04_can_fd_setup.md#13-bring-up-that-interface)
4. Whether the `interface_name` and `hand_side` field values match the robot hand that is actually connected. The SDK receives only the data of the side that you specified in the `hand_side` field

After you recover the communication, call the function that the fix of the error code names again.

> [!WARNING]
> While the communication is lost, the SDK cannot send a stop, so when the power of the robot hand is on, the actuators keep the
> last command that they received.

---

```text
[E401] cannot connect hand: no data received from <name> within 10 s
[E401] cannot connect hand: no <frames> frames from <name> within 10 s
```

- Cause: the [`connect()`](07_cpp_api_reference/hand.md#handconnect) function did not receive the required data within 10 s. The first line is for the case where no data of the robot hand arrived, and the second line is for the case where only part of it arrived. `<frames>` are the names and CAN IDs of the data kinds that did not arrive. The required data depends on the `connection_mode` field ([`ConnectionMode`](07_cpp_api_reference/types_config.md#connectionmode-enum) enum) and the `tactile_safety_policy` field value
- When the `connect()` function fails: the lifecycle is `Disconnected`. Fix the cause and call the `connect()` function again
- When the [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) function fails: the message starts with `cannot clear fault`, and the `Faulted` state stays with E401 as the cause. Call the `clear_fault()` function again
- A robot hand without tactile sensors, or one that does not use them: set the `connection_mode` field to `TactileExcluded` or the `tactile_safety_policy` field to its default `LooseSafe`

```text
[E402] cannot stop hand: stop not confirmed (CAN communication failed)
[E402] hand faulted (stop not confirmed)
```

- Cause: the SDK sent a stop, but the communication failed and it could not confirm the stop within 1 s. At the moment the lifecycle changes to `Faulted`, the SDK writes the second line as a critical log
- State: the lifecycle changes to `Faulted` and the `error_code` field value is `402`. The `issue` field value of an actuator whose stop was not confirmed is `StopUnconfirmed`
- When the [`stop()`](07_cpp_api_reference/hand.md#handstop) function fails: it throws an exception with the message on the first line. After you recover the communication, call the `clear_fault()` function, and when you cannot recover it right away, cut the power of the robot hand
- When the [`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect) function cannot confirm the stop: the SDK closes the connection and the lifecycle is `Disconnected`. The `disconnect()` function throws an exception with the message `disconnected without stop confirmation: stop not confirmed (CAN communication failed)`
- When the [`run()`](07_cpp_api_reference/hand.md#handrun) or [`home()`](07_cpp_api_reference/hand.md#handhome) function fails and the SDK cannot confirm the stop that it sent: `, then stop not confirmed (CAN communication failed)` is appended to the original failure message, and the error code is E402

```text
[E403] communication lost (no <frames>)
```

- Cause: the control and communication loop did not receive one kind of actuator data (`position`, `velocity` and `current`: 100 ms, `status`: 500 ms) and changed the lifecycle to `Faulted`. It happens in both the `Connected` and `Running` states. `<frames>` are the names and CAN IDs of the data kinds whose receiving stopped. When the `tactile_safety_policy` field value is `StrictSafe` and the receiving of tactile data stops in the `Running` state, the SDK writes the same message to the log
- State: the lifecycle is `Faulted` and the `error_code` field value is `403`
- Fix: recover the communication and then call the `clear_fault()` function

When `, last RX error: conflicting command` follows `no <frames>` in a log message, another program sent a command to the same robot hand after you connected.
End the other program and then call the `clear_fault()` function.

```text
[E403] cannot <action>: tactile frames lost (<frames>)
```

- Cause: the `connection_mode` field value is `TactileIncluded`, the `tactile_safety_policy` field value is `Safe` or `StrictSafe`, and you called the `run()` or `home()` function while the receive status of the tactile data was `Lost`
- State: the call does not change the state, and the lifecycle is `Connected`
- Fix: check the connection of the tactile sensors and then call the failed function again. To control the actuators while the tactile data is lost, set the `tactile_safety_policy` field to `LooseSafe`

```text
[E404] CAN TX failed (errno <number>: <text>)
```

- Cause: sending a command failed and the control and communication loop changed the lifecycle to `Faulted`. `(errno …)` is the error that the OS returned, and it is omitted when the OS returns no error number
- State: the lifecycle is `Faulted` and the `error_code` field value is `404`. The SDK stops transmitting to the robot hand
- Fix: recover the communication and then call the `clear_fault()` function

## 6. E5xx Actuator

E5xx means the communication is normal, but an actuator does not respond, reports an error, or did not reach the requested state.
Check the `issue` and `actuator_error_code` fields of each actuator in the `actuator_health` field that you read with the
[`get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics) function
([13.9 Actuator error codes and issues](#9-actuator-error-codes-and-issues)), and call the function that the fix of the error code names again.

---

```text
[E501] cannot <action>: actuators not responding (<list>)
```

- Cause: you called the [`run()`](07_cpp_api_reference/hand.md#handrun), [`home()`](07_cpp_api_reference/hand.md#handhome) or [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) function while an actuator had still not sent any data 1 s after the connection. `<list>` is the indexes of the actuators that did not respond, and the `issue` field value of an actuator that did not respond is `NoResponse`
- State: the call does not change the state. When the `clear_fault()` function that you called in the `Faulted` state fails, the `Faulted` state stays with E501 as the cause
- Fix: if you powered on the robot hand just now, call again after a short while. To use the robot hand without the actuators that do not respond, specify their indexes in the `disabled_actuators` field of the [`HandConfig`](07_cpp_api_reference/types_config.md#handconfig-struct) struct and create the `Hand` object again

```text
[E502] cannot <action>: actuator errors (<list>)
```

- Cause: you called the `run()` or `home()` function while an actuator had reported an error that the `actuator_safety_policy` field value ([`SafetyPolicy`](07_cpp_api_reference/types_config.md#safetypolicy-enum) enum) does not allow. `<list>` is the actuator indexes and the error names
- State: the call does not change the state, and the lifecycle is `Connected`
- Fix: clear the actuator errors with the `clear_fault()` function and then call the failed function again. When the error name is `UnderVoltageError`, check the power of the robot hand first. When the `clear_fault()` function fails with E506 or the same error repeats, contact us

```text
[E503] cannot run hand: actuators did not reach operation enabled within 4000 ms
```

- Cause: the actuators without an error did not all become enabled within 4 s. The `issue` field value of an actuator that was not enabled is `EnableTimeout`
- State: the SDK confirms the stop and then changes the lifecycle to `Connected`
- Fix: call the `run()` function again

```text
[E504] homing failed at (<k>/6) <step>: <reason> (actuators <list>)
[E504] cannot home hand: homing failed at (<k>/6) <step> (actuators <list>)
```

- Cause: one step of homing did not finish. The first line is a warning log that the SDK writes, and the second line is the message of the exception. `<list>` is the indexes of the actuators that failed. The `<reason>` for each failed step and the `issue` field value of the failed actuators are in the following table
- State: the `homing_state` field becomes `Failed`, and the SDK confirms the stop and then changes the lifecycle to `Connected`. When the `auto_home` field value is `true`, the `run()` function also throws an E504 exception
- Fix: fix the cause and call the `home()` function again. Specify the actuators that do not respond in the `disabled_actuators` field and create the `Hand` object again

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

- Cause: the communication is normal, but the actuators did not reach the stop state within 1 s. At the moment the lifecycle changes to `Faulted`, the SDK writes the second line as a critical log
- State: the lifecycle changes to `Faulted` and the `error_code` field value is `505`. The `issue` field value of an actuator whose stop was not confirmed is `StopUnconfirmed`
- When the [`stop()`](07_cpp_api_reference/hand.md#handstop) function fails: it throws an exception with the message on the first line. Call the `clear_fault()` function or cut the power of the robot hand
- When the [`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect) function cannot confirm the stop: the SDK closes the connection and the lifecycle is `Disconnected`. The `disconnect()` function throws an exception with the message `disconnected without stop confirmation: actuators did not stop within 1000 ms`
- When the `run()` or `home()` function fails and the SDK sent a stop but the actuators did not reach the stop state within 1 s: `, then actuators did not stop within 1000 ms` is appended to the original failure message, and the error code is E505

> [!WARNING]
> When the SDK cannot confirm the stop, the actuators can keep the last command.

```text
[E506] actuator errors not cleared in time, <n> actuator(s):
actuator <index> <error> for <ms> ms
```

- Cause: in the `Running` state, an actuator reported an error or was disabled without an error, and the error was not cleared and the actuator was not enabled again within the time limit. The time limit is 100 ms, and only `UnderVoltageError` when the `actuator_safety_policy` field value is `Safe` has 1 s. Under the first line of the critical log, the SDK writes one line for each actuator whose error was not cleared
- State: the lifecycle is `Faulted` and the `error_code` field value is `506`. The `issue` field value of an actuator whose error was not cleared is `ErrorClearFailed`
- Fix: call the `clear_fault()` function. When the error name is `UnderVoltageError`, check the power of the robot hand first. When the `clear_fault()` function fails with E506 or the same error repeats, contact us

```text
[E506] cannot clear fault: actuator errors not cleared (<list>)
```

- Cause: the `clear_fault()` function could not clear the actuator errors within 1 s. When only errors that the `actuator_safety_policy` field value allows remain, the `clear_fault()` function succeeds and the SDK writes a warning log
- State: when you called the function in the `Connected` state, the `Connected` state stays, and when you called it in the `Faulted` state, the `Faulted` state stays with E506 as the cause. The `issue` field value of an actuator that still has an error is `ErrorClearFailed`
- Fix: call the `clear_fault()` function again. When the error name is `UnderVoltageError`, check the power of the robot hand first. When the call fails again with the same message, contact us

```text
[E507] actuator error limit reached (3 of 3), <n> actuator(s) in error:
actuator <index> <error>
```

- Cause: the actuator error count in the `Running` state reached 3. The SDK counts a newly reported error and a disable without an error (`EnableLost`) as 1 each. When the `actuator_safety_policy` field value is `Safe`, the SDK does not count `UnderVoltageError`
- State: the lifecycle is `Faulted` and the `error_code` field value is `507`. The `issue` field value of an actuator that was in the error state at the moment of the 3rd error is `ErrorLimitReached`
- Fix: call the `clear_fault()` function. When the error name is `UnderVoltageError`, check the power of the robot hand first. When the `clear_fault()` function fails with E506 or the same error repeats, contact us. The SDK restarts the count from 0 each time the `run()` or `home()` function starts the `Running` state

## 7. E6xx Control and communication loop

```text
[E601] cannot connect hand: failed to start SDK threads (<reason>)
```

- Cause: the SDK could not create a thread. `<reason>` is the error that the OS returned
- When the [`connect()`](07_cpp_api_reference/hand.md#handconnect) function fails: the lifecycle is `Disconnected`
- When the [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) function fails: the message starts with `cannot clear fault`, and the `Faulted` state stays with E601 as the cause
- Fix: check the thread and memory limits of the process and then call the failed function again

```text
[E602] control loop terminated, stop sent without confirmation (<reason>)
```

- Cause: the control and communication loop ended with an exception. It is an SDK internal error
- State: the lifecycle is `Faulted` and the `error_code` field value is `602`. The SDK sends a stop and does not confirm it
- Fix: call the `clear_fault()` function

## 8. E9xx Unexpected errors

```text
[E901] cannot <action>: unexpected failure (<detail>)
```

- Cause: an unexpected exception happened inside the SDK. It is an SDK internal error. `<action>` is the failed call, and `<detail>` is the message of the SDK internal exception. For an exception without a message, `<detail>` is `unknown exception`
- State: the `set_*()` functions and the `reset_tactile_bias()` function return `false`, and the SDK writes the E901 message as a warning log

```text
[E902] cannot <action>: <reason>
```

- Cause: the internal state of the SDK is different from what the SDK expected. It is an SDK internal error. In a `Faulted` state whose cause was not recorded, `<reason>` is `hand faulted` without parentheses

## 9. Actuator error codes and issues

The `actuator_health` field that you read with the [`get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics) function
contains the `issue` and `actuator_error_code` fields of each actuator. An example that prints the actuators that have a problem is in
[6.8.5.1 State values](06_cpp_usage_guide.md#851-state-values).

### 9.1 Actuator error codes

The value of the `actuator_error_code` field is a value of the [`ActuatorErrorCode`](07_cpp_api_reference/types_diagnostics.md#actuatorerrorcode-enum)
enum, and `None` means the actuator has no error. When an actuator reports an error, the SDK writes the warning log
`actuator <index> <name> (0x<code>)`. You clear an actuator error with the
[`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) function. When the `actuator_error_code` field value is
`UnderVoltageError`, check the power of the robot hand first. When the error is not cleared or the same error repeats, contact us.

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
| A value not in the table | The code that the actuator sent<br>Return value of the `to_string()` function: `"Unknown"`<br>Log: `Unknown (0x<code>)` |

### 9.2 Actuator issues

The `issue` field is a problem that the SDK detected and recorded for each actuator, and its values are the values of the
[`ActuatorIssue`](07_cpp_api_reference/types_diagnostics.md#actuatorissue-enum) enum.

| Value | When it is recorded | Error code |
|---|---|---|
| `NoResponse` | The actuator had still not sent any data 1 s after the connection | [E501](#6-e5xx-actuator) |
| `EnableTimeout` | The `run()` function could not enable the actuator within 4 s | [E503](#6-e5xx-actuator) |
| `ErrorLimitReached` | The actuator was in the error state at the moment the actuator error count in the `Running` state reached 3 | [E507](#6-e5xx-actuator) |
| `StopUnconfirmed` | The stop confirmation was not received | [E402](#5-e4xx-communication), [E505](#6-e5xx-actuator) |
| `HomingEnableTimeout` · `HomingDisableTimeout` · `HomingReEnableTimeout` | Homing steps 1 to 3 did not finish within the time limit | [E504](#6-e5xx-actuator) |
| `HomingSetHomeError` · `HomingSetHomeTimeout` | `HomingSetHomeError`: the actuator reported an error in homing step 6<br>`HomingSetHomeTimeout`: homing step 6 did not finish within the time limit | [E504](#6-e5xx-actuator) |
| `ErrorClearFailed` | The error was not cleared within the time limit in the `Running` state<br>The `clear_fault()` function could not clear the error | [E506](#6-e5xx-actuator) |
