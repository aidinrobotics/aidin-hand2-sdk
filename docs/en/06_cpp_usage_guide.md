[← AIDIN Hand Gen2 SDK](../../README.md) | English | [한국어](../ko/06_cpp_usage_guide.md)

# C++ usage guide

The AIDIN Hand Gen2 is a robot hand that moves 21 joints (16 active and 5 passive) with 16 actuators
across five fingers, and it carries tactile sensors on the fingertips, the finger segments, and the
palm. This document explains how you connect the SDK to a user application and control the robot
hand.
</br>It starts with the types and the configuration, then covers state transitions, homing,
control settings, commands, kinematics, observation, diagnostics, and error handling in that order.
Complete [Build and installation](05_sdk_build_and_install.md) first.

Every symbol lives in the `aidin_hand2` namespace, and the code in this document uses `ah2` as an
alias. For the list of symbols and fields, see the [API reference](07_cpp_api_reference.md).

Each chapter ends with the examples that run what the chapter describes. The examples are in
[`cpp/examples/`](../../cpp/examples) and the SDK build produces them, so run the executable of the
same name under `cpp/build/`. Each takes three arguments, the side, the interface and the hand model,
and the defaults are `right`, `can0` and `gen2`.

```bash
./cpp/build/04_homing left can0 gen2b      # [right|left] [interface] [gen2|gen2b]
```

Every example prints its results to the terminal, and on `Ctrl-C` or `Ctrl-Z` it leaves the loop it
is running, confirms the quick stop, and disconnects before it exits. The first comment of each file
states what the example demonstrates and whether the AIDIN Hand Gen2 actually moves, so read it
before you run it.

## Contents

&nbsp;&nbsp;[**1. HandManager and Hand**](#1-handmanager-and-hand)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[1.1 Types](#11-types)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[1.2 HandConfig](#12-handconfig)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[1.2.1 Connection mode](#121-connection-mode)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[1.2.2 Safety policy](#122-safety-policy)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[1.3 Create and destroy](#13-create-and-destroy)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[1.4 HandDescription](#14-handdescription)<br>
&nbsp;&nbsp;[**2. Lifecycle**](#2-lifecycle)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[2.1 Lifecycle states](#21-lifecycle-states)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[2.2 State transition calls](#22-state-transition-calls)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[2.3 Transition confirmation](#23-transition-confirmation)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[2.3.1 Confirmation criteria](#231-confirmation-criteria)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[2.3.2 Confirmation failure](#232-confirmation-failure)<br>
&nbsp;&nbsp;[**3. Homing**](#3-homing)<br>
&nbsp;&nbsp;[**4. Control settings**](#4-control-settings)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[4.1 Max effort](#41-max-effort)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[4.2 Controllers](#42-controllers)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[4.2.1 Joint position controller](#421-joint-position-controller)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[4.2.2 Joint impedance controller](#422-joint-impedance-controller)<br>
&nbsp;&nbsp;[**5. Command**](#5-command)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.1 Command types](#51-command-types)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.2 Validation and clamp](#52-validation-and-clamp)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.2.1 Rejected by state](#521-rejected-by-state)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.2.2 Rejected by value](#522-rejected-by-value)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.2.3 Workspace clamp](#523-workspace-clamp)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.3 Command lifetime](#53-command-lifetime)<br>
&nbsp;&nbsp;[**6. Kinematics**](#6-kinematics)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[6.1 Conversion functions](#61-conversion-functions)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[6.2 Active and passive joints](#62-active-and-passive-joints)<br>
&nbsp;&nbsp;[**7. HandState**](#7-handstate)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[7.1 ActuatorState](#71-actuatorstate)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[7.2 JointState](#72-jointstate)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[7.3 TactileState](#73-tactilestate)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[7.4 CommandedState](#74-commandedstate)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[7.4.1 What controlled the robot hand](#741-what-controlled-the-robot-hand-source)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[7.4.2 Command and setpoint](#742-command-and-setpoint-targetsetpoint)<br>
&nbsp;&nbsp;[**8. Diagnostics**](#8-diagnostics)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.1 Actuator errors](#81-actuator-errors)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.2 Communication loss](#82-communication-loss)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.3 Diagnostic record](#83-diagnostic-record)<br>
&nbsp;&nbsp;[**9. Error handling**](#9-error-handling)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.1 Exception](#91-exception)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.2 Detecting a failure](#92-detecting-a-failure)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.3 Recovery patterns](#93-recovery-patterns)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.3.1 Self-managed lifecycle](#931-self-managed-lifecycle)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.3.2 Externally managed lifecycle](#932-externally-managed-lifecycle)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.3.3 Exit on failure](#933-exit-on-failure)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.4 Recovering from Faulted](#94-recovering-from-faulted)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.5 When the program ends](#95-when-the-program-ends)

## 1. HandManager and Hand

### 1.1 Types

The SDK reaches the AIDIN Hand Gen2 through [`HandManager`](07_cpp_api_reference/hand_manager.md#handmanager) and [`Hand`](07_cpp_api_reference/hand.md#hand).

| Type | Description |
|---|---|
| `HandManager` | The factory that creates and destroys a `HandCore`. It returns a `Hand` |
| `Hand` | A handle that references one `HandCore`. It connects, controls, configures, and queries |

`HandCore` is an internal class that controls the AIDIN Hand Gen2 over CAN FD. The public headers
do not define it, so you cannot create or reference it directly. `HandManager` owns it, and
`destroy()` destroys it.

### 1.2 HandConfig

[`HandConfig`](07_cpp_api_reference/types_config.md#handconfig) configures how a `Hand` behaves. The `interface_name`, `hand_side` and
`hand_model` fields are constructor arguments, and the remaining fields have defaults.

The following example builds a config with every field written out.

```cpp
// These values are an example, not the defaults. The table below lists the defaults.
ah2::HandConfig config{"can0", ah2::HandSide::Left, ah2::HandModel::Gen2};  // the 3 constructor arguments are required
config.auto_home             = false;
config.rt_cpu_affinity       = -1;
config.disabled_actuators    = {};                                   // for example, {3, 7}
config.connection_mode       = ah2::ConnectionMode::HandAndTactile;
config.hand_safety_policy    = ah2::SafetyPolicy::Safe;
config.tactile_safety_policy = ah2::SafetyPolicy::Safe;
```

| Field | Type | Default | Description |
|---|---|---|---|
| `interface_name` | `std::string` | required | The name of the CAN interface |
| `hand_side` | [`HandSide`](07_cpp_api_reference/types_description.md#enum-handside) | required | Which side the robot hand is, left or right |
| `hand_model` | [`HandModel`](07_cpp_api_reference/types_description.md#enum-handmodel) | required | The robot hand's model (`Gen2` or `Gen2B`) |
| `auto_home` | `bool` | `true` | Whether [`run()`](07_cpp_api_reference/hand.md#handrun) also homes.</br> It homes only when the `homing_state` value is not `Succeeded` |
| `rt_cpu_affinity` | `int` | `-1` | The CPU that the SDK pins the thread of the control and communication loop to.</br> `-1` pins nothing |
| `disabled_actuators` | `std::vector<int>` | `{}` | The [actuator index](07_cpp_api_reference/types_description.md#actuator-index) values that the SDK leaves out of operation |
| `connection_mode` | [`ConnectionMode`](07_cpp_api_reference/types_config.md#enum-connectionmode) | `HandAndTactile` | The CAN frames that the SDK uses. [6.1.2.1 Connection mode](#121-connection-mode) |
| `hand_safety_policy` | [`SafetyPolicy`](07_cpp_api_reference/types_config.md#enum-safetypolicy) | `Safe` | How strictly the SDK handles actuator errors. [6.1.2.2 Safety policy](#122-safety-policy) |
| `tactile_safety_policy` | [`SafetyPolicy`](07_cpp_api_reference/types_config.md#enum-safetypolicy) | `Safe` | How strictly the SDK handles tactile frame loss. [6.1.2.2 Safety policy](#122-safety-policy) |

If the `interface_name` field is empty, or if the `hand_side` or `hand_model` field holds a value that
the enum does not define, the constructor throws an exception from E101 to E103. The control loop
runs at a fixed 500 Hz.

The `disabled_actuators` field names the actuators that the SDK leaves unpowered. Use it when you
run the robot hand while excluding an actuator that is physically absent, or one that you do not
use for now because it has failed. The SDK also leaves the listed actuators out of homing and error
monitoring. Homing succeeds only when every actuator outside the list enables, so put an actuator
that does not respond into this field. List the actuators **by finger** whenever you can. `create()`
ignores an index outside `0` to `15` and writes the warning log
`disabled_actuators: ignoring out-of-range index <index>`.

#### 1.2.1 Connection mode

The robot hand sends 4 actuator frames and 8 tactile frames (5 finger frames and 3 palm frames). The
`connection_mode` field decides which of these frames the SDK uses.

| `connection_mode` | Frames used | When to use |
|---|---|---|
| `HandAndTactile` | The 4 actuator frames and the 8 tactile frames | The default. A robot hand with tactile sensors |
| `HandOnly` | The 4 actuator frames | The robot hand has no tactile sensors, or you do not use the tactile values |
| `TactileOnly` | The 8 tactile frames | You read only the tactile values without moving the actuators |

[`connect()`](07_cpp_api_reference/hand.md#handconnect) succeeds only after every frame in use
arrives at least once, and the SDK judges communication loss from the frames in use only
([6.8.2 Communication loss](#82-communication-loss)). In `HandAndTactile`, the `tactile_safety_policy`
field decides whether `connect()` waits for the tactile frames and what happens when they stop.

`TactileOnly` does not control the actuators, so the SDK rejects
[`run()`](07_cpp_api_reference/hand.md#handrun) and
[`home()`](07_cpp_api_reference/hand.md#handhome) with E104. One tactile frame is enough to connect,
and the hand does not become `Faulted` when the tactile frames stop.

#### 1.2.2 Safety policy

The `hand_safety_policy` field decides how strictly the SDK handles actuator errors, and the
`tactile_safety_policy` field does the same for tactile frame loss. Both take the `LooseSafe`, `Safe`
or `StrictSafe` value of [`SafetyPolicy`](07_cpp_api_reference/types_config.md#enum-safetypolicy), and
both default to `Safe`.

The `hand_safety_policy` field handles actuator errors as follows. "During a run" in the table means
while the `lifecycle` is `Running`, and one run lasts from entering `Running` until leaving it.

| Actuator error | `LooseSafe` | `Safe` | `StrictSafe` |
|---|---|---|---|
| Present when `run()` or `home()` starts | Clear it and continue | Reject (E502) | Reject (E502) |
| 3rd one during a run | Continue the run | `Faulted` (E507) | `Faulted` (E507) |
| Not cleared within 100 ms during a run | Continue the run | `Faulted` (E506) | `Faulted` (E506) |
| Remains after [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) | Success | Failure (E506) | Failure (E506) |

- `Safe` handles only `UnderVoltageError` differently. At the start it clears the error and
  continues, it does not count the error, it waits up to 1000 ms, and `clear_fault()` succeeds even
  if the error remains.
- An enable that drops without an error (`EnableLost`) also counts as an error. The count starts
  from 0 each time the hand enters `Running`.
- [6.8.1 Actuator errors](#81-actuator-errors) covers how the SDK treats an actuator that reports an
  error during a run.

The `tactile_safety_policy` field handles tactile frame loss, and the SDK uses it only when
`connection_mode` is `HandAndTactile`.

| Tactile frames | `LooseSafe` | `Safe` | `StrictSafe` |
|---|---|---|---|
| `connect()` | Does not wait | Waits for all 8 | Waits for all 8 |
| Lost when `run()` or `home()` starts | Continue | Reject (E403) | Reject (E403) |
| Lost during a run | Warning log | Warning log | `Faulted` (E403) |

> [!WARNING]
> If `hand_safety_policy` is `LooseSafe`, the robot hand does not stop even when actuator errors
> repeat. Use it only for development and hardware checks. The SDK writes a warning log when it
> connects.

### 1.3 Create and destroy

[`create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate) creates a `HandCore` and returns a `Hand` that references that `HandCore`.
[`connect()`](07_cpp_api_reference/hand.md#handconnect) opens the CAN connection.

```cpp
ah2::HandManager manager;
ah2::Hand hand = manager.create(config);
```

A `Hand` cannot be copied, only moved. One `create()` call gives one handle, so pass the `Hand` by
reference when you hand it to another function.

```cpp
void grip(ah2::Hand& hand);   // a function that uses a Hand takes it by reference
```

- After a [`destroy()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy) or [`destroy_all()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy_all) call, or after the manager is destroyed, a `Hand` that
  referenced the destroyed `HandCore` becomes invalid, and any method call on it throws an E207
  exception.
- `destroy()` confirms the actuator quick stop of a hand in `Running`, closes the connection, and
  then destroys the `HandCore`, so you can omit the [`stop()`](07_cpp_api_reference/hand.md#handstop) and [`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect)
  calls before `destroy()`. [6.9.5 When the program ends](#95-when-the-program-ends) covers a program
  that ends without destroying the hand.
- You can call the methods of a `Hand` from several threads. The state transition functions run one
  at a time, and `stop()` or `disconnect()` ends a [`run()`](07_cpp_api_reference/hand.md#handrun) or
  [`home()`](07_cpp_api_reference/hand.md#handhome) call that waits on another thread with E203.

One `HandManager` can own several `HandCore` instances. To use two robot hands together, call
`create()` twice with configs that differ in the `interface_name` and `hand_side` fields. Each hand
has its own `HandCore` and its own control loop, so the two run independently. `destroy_all()` and
the destruction of the manager destroy every `HandCore` that the manager owns.

### 1.4 HandDescription

[`HandDescription`](07_cpp_api_reference/types_description.md#handdescription) is the array layout of
a hand model. Every array of the state, the commands, the settings, the diagnostics and the
kinematics is a `std::vector`, and the `HandDescription` of the hand decides its length and order.
Do not write an array count as a number: read it from the `HandDescription`.

Read the `HandDescription` with [`get_description()`](07_cpp_api_reference/hand.md#handget_description)
of the `Hand`. The model comes from the `hand_model` field of `HandConfig`, so you can read it before
`connect()`. Build commands and states from the `HandDescription` as follows.

```cpp
const ah2::HandDescription& description = hand.get_description();

ah2::JointPositionCommand command(description);   // target holds active_joint_count zeros
ah2::HandState state(description);                // every array at the model's length
```

| Field | What it decides | Gen2 and Gen2B |
|---|---|---|
| `actuator_count` | The length of an actuator command, `ActuatorState`, the max effort and `actuator_health` | 16 |
| `joint_count` | The length of `JointState`, passive joints included | 21 |
| `active_joint_count` | The length of a joint command and of `stiffness` | 16 |
| `taxel_count` | The length of `TactileState` | 143 |
| `actuator_names` · `joint_names` | The name at each index of the actuator and joint arrays | `thumb_actuator0`, `thumb_joint0` and so on |
| `active_joints` | The joint index of each active joint | `0, 1, 2, 3, 5, 6, 7, 9, …` |
| `tactile_areas` | The tactile areas that the hand has, in buffer order | `Thumb` to `Baby`, `Palm` |
| `frame_names` | The order of `link_health` and the frame names | 12 |

To read it without a hand, pass a `HandModel` to the free function
[`get_description()`](07_cpp_api_reference/types_description.md#get_description). Both functions return
a reference to the same object for the same model, and that object stays valid until the program
ends. If you pass a value that `HandModel` does not define, the free function throws an E103
exception.

```cpp
const ah2::HandDescription& description = ah2::get_description(ah2::HandModel::Gen2B);
```

You can also use two robot hands of different models in one program. Build the arrays and the
commands of each hand from that hand's `get_description()`, and do not share them between the two
hands.

```cpp
ah2::HandConfig left_config{"can0", ah2::HandSide::Left, ah2::HandModel::Gen2};
ah2::HandConfig right_config{"can1", ah2::HandSide::Right, ah2::HandModel::Gen2B};
ah2::Hand left  = manager.create(left_config);
ah2::Hand right = manager.create(right_config);

ah2::JointPositionCommand left_command(left.get_description());
ah2::JointPositionCommand right_command(right.get_description());
ah2::HandState left_state(left.get_description());
ah2::HandState right_state(right.get_description());
```

If an array of a command or a setting differs in length from the `HandDescription` of the hand, the
SDK throws an E109 exception. Gen2 and Gen2B share the array lengths and order and differ in their
kinematics, so pass each hand's own `hand_model` value to the kinematics functions
([6.6 Kinematics](#6-kinematics)).

> [!TIP]
> The following examples run what this chapter describes.
>
> - [`01_create_and_destroy.cpp`](../../cpp/examples/01_create_and_destroy.cpp): `HandManager` owns
>   the resources, a `Hand` is a handle that can only be moved, and after `destroy()` that handle
>   throws an E207 exception. It runs without a robot hand.
> - [`02_two_hands.cpp`](../../cpp/examples/02_two_hands.cpp): creates two robot hands under one
>   `HandManager` and prints the cycles of each, which advance independently of one another.

## 2. Lifecycle

### 2.1 Lifecycle states

The lifecycle of a [`Hand`](07_cpp_api_reference/hand.md#hand) is one of the following 4 states that the [`HandLifecycle`](07_cpp_api_reference/types_state.md#enum-handlifecycle) enum defines.
Read the current lifecycle with [`get_lifecycle()`](07_cpp_api_reference/hand.md#handget_lifecycle).</br></br>

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/lifecycle/lifecycle_dark.svg">
  <img src="../assets/lifecycle/lifecycle.svg" alt="Hand lifecycle state transitions">
</picture>

| State | Description |
|---|---|
| `Disconnected` | The CAN socket is not open. The hand is in this state right after `create()` and after `disconnect()` completes. |
| `Connected` | The CAN socket is open and the SDK receives the frames of the robot hand, but it sends nothing, so the actuators hold no torque. The hand is also in this state after `stop()` confirms the quick stop. |
| `Running` | The SDK has confirmed the actuator enable and sends control commands. `set_command()` works only in `Running`. |
| `Faulted` | An error has made the SDK stop communication and control. Only `clear_fault()` or `disconnect()` moves the hand out of this state. |

The `lifecycle` is an observed value, not a requested one. For example, the hand stays `Connected`
until `run()` confirms the enable. Only the SDK makes the hand `Faulted`, and
[6.9.2 Detecting a failure](#92-detecting-a-failure) lists the events that do so.

### 2.2 State transition calls

A state transition function returns only after it confirms the action that it requested.

| Method | Precondition | Postcondition | Confirmation | Timeout |
|---|---|---|---|---|
| [`connect()`](07_cpp_api_reference/hand.md#handconnect) | `Disconnected` | `Connected` | Every frame in use arrives | 10 s |
| [`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect) | Any state | `Disconnected` | Quick stop if the hand was `Running` | 1000 ms |
| [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) | `Connected` · `Faulted` | `Connected` | (Reconnect if the hand was `Faulted`) → actuator error clear | 10 s + 1000 ms |
| [`run()`](07_cpp_api_reference/hand.md#handrun) | `Connected` | `Running` | Actuator enable | 4000 ms |
| [`stop()`](07_cpp_api_reference/hand.md#handstop) | `Running` | `Connected` | Quick stop | 1000 ms |
| [`home()`](07_cpp_api_reference/hand.md#handhome) | `Connected` · `Running` | `Running` | Actuator enable and homing completion | Per step ([E504](13_error_messages.md#6-e5xx-actuator)) |

- A call from a state outside the precondition column throws an E2xx exception
  ([13.3 E2xx Call order](13_error_messages.md#3-e2xx-call-order)).
- In `Faulted`, only `clear_fault()` and `disconnect()` are allowed, and the SDK rejects any other
  function with the code of the event that made the hand `Faulted`
  ([13.1.3 Calls refused in Faulted](13_error_messages.md#13-calls-refused-in-faulted)).
- If `auto_home=true` and `homing_state` is not `Succeeded`, `run()` also homes, and it takes the
  same time limit as `home()`.
- A `run()`, `home()` or `clear_fault()` call made within 1 second after `connect()` waits until
  1 second has passed since the first frame. The reason is that the SDK marks a frame that did not
  arrive in that second, and an actuator that sent no data in it, as missing.
- If the SDK has already confirmed the postcondition, the call succeeds without doing anything
  (`connect()` in `Connected`, `disconnect()` in `Disconnected`, `run()` in `Running`, `stop()` in
  `Connected`). If a transition was requested but not yet confirmed, the call waits for the
  confirmation.

[6.3 Homing](#3-homing) describes what `home()` does, and
[6.5.3 Command lifetime](#53-command-lifetime) covers how a state transition affects the command in
effect.

> [!NOTE]
> You can call the following functions from any state, including `Faulted`, whatever the lifecycle
> is.
>
> - [`set_max_effort()`](07_cpp_api_reference/hand.md#handset_max_effort) · [`get_max_effort()`](07_cpp_api_reference/hand.md#handget_max_effort)
> - [`set_controller_config()`](07_cpp_api_reference/hand.md#handset_controller_config) · [`get_joint_position_config()`](07_cpp_api_reference/hand.md#handget_joint_position_config) · [`get_joint_impedance_config()`](07_cpp_api_reference/hand.md#handget_joint_impedance_config)
> - [`get_lifecycle()`](07_cpp_api_reference/hand.md#handget_lifecycle) · [`get_state()`](07_cpp_api_reference/hand.md#handget_state) · [`get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics) · [`get_hand_info()`](07_cpp_api_reference/hand.md#handget_hand_info)
> - [`get_command_mode()`](07_cpp_api_reference/hand.md#handget_command_mode) · [`get_tactile_bias()`](07_cpp_api_reference/hand.md#handget_tactile_bias)
>
> [`set_command()`](07_cpp_api_reference/hand.md#handset_command) does not change the lifecycle, but
> you can call it only in `Running`, and every command other than `Idle` needs the `homing_state`
> value to be `Succeeded`. For the full conditions, see
> [6.5.2 Validation and clamp](#52-validation-and-clamp). You can call the two functions that change the
> tactile bias in `Connected` and `Running` ([6.7.3 TactileState](#73-tactilestate)).

### 2.3 Transition confirmation

A state transition function sends the transition request and then waits until it confirms the actual
behavior. The function returns successfully only after that confirmation. Each function confirms the
following.

- `connect()` confirms that the frames that `connection_mode` uses arrive.
- `run()` checks the robot hand and then confirms that the actuators have enabled.
- `home()` runs the same checks as `run()` and then confirms the actuator enable and the homing
  completion.
- `stop()` and `disconnect()` confirm that the actuators have reached quick stop.
- `clear_fault()` first confirms that the frames arrive again if the hand was `Faulted`, and then
  confirms that the actuator errors have cleared.

The time limits follow the table in [6.2.2 State transition calls](#22-state-transition-calls).

#### 2.3.1 Confirmation criteria

▪ **Connection** (`connect()`, `clear_fault()` from `Faulted`)

- `HandAndTactile` succeeds only after all 4 actuator frames and all 8 tactile frames arrive at
  least once. If `tactile_safety_policy` is `LooseSafe`, it waits for the 4 actuator frames only.
- `HandOnly` succeeds when the 4 actuator frames arrive, and `TactileOnly` when one tactile frame
  arrives.
- While it waits, the SDK writes an info log every second. If the frames do not arrive within
  10 seconds, the E401 message names the missing frames.

▪ **Start checks** (`run()`, `home()`)

If any of the following holds, the SDK rejects the call without changing anything.

- The tactile frames are lost (E403). This applies when `tactile_safety_policy` is `Safe` or
  `StrictSafe`.
- An actuator has sent no data (E501).
- An actuator reports an error that `hand_safety_policy` does not allow (E502). The SDK clears an
  allowed error while it enables the actuators.

▪ **enable** (`run()`)

- The SDK leaves out the actuators that the `disabled_actuators` field names and the actuators that
  report an error.
- The confirmation succeeds when every remaining actuator reaches Operation Enabled.
- `home()` is stricter. Every actuator outside the `disabled_actuators` field must enable.

▪ **quick stop** (`stop()`, `disconnect()`)

- The SDK leaves out the actuators that the `disabled_actuators` field names, the actuators that have
  not moved once in this connection, and the actuators that report an error. None of the three
  holds torque to release.
- The confirmation succeeds when every remaining actuator reaches the quick stop state.

▪ **Error clear** (`clear_fault()`)

- If an actuator has sent no data, the call fails with E501 without clearing anything.
- The call succeeds when every actuator that reported an error has cleared it. If only errors that
  `hand_safety_policy` allows remain, the call writes a warning log and succeeds.

#### 2.3.2 Confirmation failure

If a state transition function cannot confirm its condition within the time limit, it throws an
exception. What happens next depends on the function.

| Method | On failure | Lifecycle after failure |
|---|---|---|
| `connect()` | Closes the socket | `Disconnected` |
| `disconnect()` | Closes the connection anyway and throws | `Disconnected` |
| `clear_fault()` | Called in `Connected`: no change<br>Called in `Faulted`: the failed code becomes the new cause ([6.9.4 Recovering from Faulted](#94-recovering-from-faulted)) | `Connected`<br>`Faulted` |
| `run()` | Command `Idle` → quick stop confirmation | `Connected` |
| `stop()` | The actuators may still hold the last command | `Faulted` |
| `home()` | `homing_state` `Failed` → command `Idle` → quick stop confirmation | `Connected` |

- If `run()` or `home()` cannot confirm the quick stop either, the hand becomes `Faulted`. The code is
  E402 or E505, and the message also carries the reason of the first failure.
- If the hand becomes `Faulted` while the function waits, the function does not wait for the time
  limit. It throws an exception with the code of the event that made the hand `Faulted`.
- If `stop()` or `disconnect()` on another thread interrupts the wait of `run()` or `home()`, the
  interrupted call throws E203.
- A second call to the same function does not continue the previous call. **It checks again from the
  start against the lifecycle and the actuator state at that moment.**

> [!TIP]
> The following example runs what this chapter describes.
>
> - [`03_lifecycle_walkthrough.cpp`](../../cpp/examples/03_lifecycle_walkthrough.cpp): offers the
>   transition calls behind number keys. Every call is available from every lifecycle, so you see
>   the refusals as well, and the state line keeps refreshing, so disconnecting the CAN cable shows
>   the transition to `Faulted`.

## 3. Homing

Homing is the procedure that pushes each finger to its hard stop and takes that hard stop as the
origin. No absolute reference position exists until homing completes. Because of that, until
[`homing_state`](07_cpp_api_reference/types_state.md#enum-homingstate) becomes `Succeeded`, the SDK
rejects every [`set_command()`](07_cpp_api_reference/hand.md#handset_command) call other than [`Idle`](07_cpp_api_reference/types_command.md#idle) with an E205 exception.

[`home()`](07_cpp_api_reference/hand.md#handhome) waits until homing completes, and it throws an exception on failure. The following
example handles that exception.

```cpp
try {
  hand.home();
} catch (const ah2::Exception& error) {
  // for E504, check the step and the actuator index in the message
}
```

- When you call it from a state other than `Running`, homing enables the actuators, and the hand
  becomes `Running` at the moment the SDK confirms the enable. Because of that, you do not need to
  call [`run()`](07_cpp_api_reference/hand.md#handrun) first.
- At the start it runs the same checks as `run()`, and it continues only when every actuator outside
  the `disabled_actuators` field enables.
- If `auto_home=true`, `run()` homes on its own. When the `homing_state` value is not `Succeeded`,
  even a `run()` call from `Running` starts homing, so the fingers move to their hard stops.
- On success, the SDK applies a command that holds every actuator at encoder count `1000`.
- On failure, `homing_state` becomes `Failed` and `home()` throws an E504 exception. The message
  carries the failed step and the actuator index, and the SDK also records the failure in the
  `issue` field of the failed actuator, the problem that the SDK records per actuator
  ([6.8.1 Actuator errors](#81-actuator-errors)).
- [`connect()`](07_cpp_api_reference/hand.md#handconnect) and
  [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) from `Faulted` make a new
  connection, so they return the `homing_state` value to `NotRun`. You must home again after either.

> [!WARNING]
> If something blocks a finger from extending fully, the SDK takes the blocked point as the hard
> stop, and `homing_state` becomes `Succeeded` with a shifted origin. Clear the surroundings before
> homing and do not touch the robot hand until homing completes. Confirm the completion through the
> `homing_state` value of `Succeeded` or through `homing complete` in the log.

> [!TIP]
> The following example runs what this chapter describes.
>
> - [`04_homing.cpp`](../../cpp/examples/04_homing.cpp): sends a joint command before homing, which
>   the SDK rejects with an E205 exception, then sends the same command after homing, which the SDK
>   applies. It prints the encoder counts from before and after as well.

## 4. Control settings

The control settings are the max effort and the controller configuration, and together they decide
how the SDK turns a command into the value that it sends to the actuators. Every cycle the SDK sends
each actuator either a position (in encoder counts) or an effort (in units of 0.1% of the rated
current, where the sign carries the direction). The rated current is 400 mA on every actuator, so
`1000` (100%) means 400 mA.

You can call both settings at any time, whatever the lifecycle is, and they survive
[`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect) and [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault).

### 4.1 Max effort

The max effort is the upper bound of the effort that the SDK sends to an actuator. Its unit is 0.1%
of the rated current, and its default is `1000`. If you pass a value outside `[0, 2000]`, the SDK
clamps the value to that range and applies it. If you pass a NaN or an Inf, the call throws an E105
exception.

Set the bound with [`set_max_effort()`](07_cpp_api_reference/hand.md#handset_max_effort). To apply the same value to every actuator, pass a single
`double`.

```cpp
hand.set_max_effort(1000.0);
```

To apply a different value per actuator, pass a `std::vector<double>` that holds `actuator_count`
values. If the length differs, `set_max_effort()` throws an E109 exception and keeps the existing
values. The following example applies `1000` to the thumb actuators and `800` to the other
actuators.

```cpp
const ah2::HandDescription& description = hand.get_description();

std::vector<double> max_effort(description.actuator_count, 800.0);
for (std::size_t a = 0; a < description.actuator_count; ++a) {
  if (description.actuator_finger[a] == ah2::Finger::Thumb) max_effort[a] = 1000.0;
}
hand.set_max_effort(max_effort);
```

Read the value in effect with [`get_max_effort()`](07_cpp_api_reference/hand.md#handget_max_effort).
`get_max_effort()` returns `actuator_count` values in actuator order.

### 4.2 Controllers

A controller turns a command into the value that the SDK sends to the actuators. The filter and the
gains that each controller uses live in
[`JointPositionConfig`](07_cpp_api_reference/types_config.md#jointpositionconfig) and
[`JointImpedanceConfig`](07_cpp_api_reference/types_config.md#jointimpedanceconfig), and you pass one
of the two to [`set_controller_config()`](07_cpp_api_reference/hand.md#handset_controller_config).
The settings of the controller that you did not pass stay as they are. You can call it at any time,
and it takes effect from the next cycle. If you never call it, every field keeps its default.

If a value is non-finite or outside its allowed range, or if an array has the wrong length,
`set_controller_config()` throws an exception from E106 to E109 and keeps the existing settings. Each
controller's section gives the allowed ranges.

#### 4.2.1 Joint position controller

The joint position controller turns a joint angle command into an actuator position. A deadband and
a low-pass filter on the input remove noise and discontinuous changes.

```cpp
ah2::JointPositionConfig position;
position.filter_enabled = true;
position.cutoff_freq    = 10.0;      // Hz
position.deadband       = 0.000873;  // rad
hand.set_controller_config(position);
```

| Field | Type | Default | Description |
|---|---|---|---|
| `filter_enabled` | `bool` | `true` | Whether the filter runs. `false` skips both the deadband and the low-pass filter |
| `cutoff_freq` | `double` | `10.0` | The cutoff frequency [Hz]. `0` skips it |
| `deadband` | `double` | `0.000873` | The size of the change to ignore [rad]. `0` skips it |

If the `cutoff_freq` or `deadband` value is non-finite or negative, the call throws an E106
exception. Match the `cutoff_freq` value to the rate at which the input actually updates. A lower
value adds delay, and a higher value weakens the filter. Read the values in effect with
[`get_joint_position_config()`](07_cpp_api_reference/hand.md#handget_joint_position_config).

#### 4.2.2 Joint impedance controller

The joint impedance controller turns a joint angle command into an actuator effort. Because the
effort is proportional to the displacement from the target, use this controller when you let a
finger yield to an external force or control the grasping force. `stiffness` is 0 to 1 per joint,
and the SDK sets the damping.

Build a `JointImpedanceConfig` from the
[`HandDescription`](07_cpp_api_reference/types_description.md#handdescription).
`JointImpedanceConfig(description)` holds the model defaults, and
[`get_joint_impedance_config()`](07_cpp_api_reference/hand.md#handget_joint_impedance_config) returns
the values in effect. The `stiffness` field is in active joint order, so to pick a joint by its
name, go through the joint index in the `active_joints` field.

The following example sets the j2 of the index finger to `0.5` and the other joints to the default
`0.8`.

```cpp
const ah2::HandDescription& description = hand.get_description();

ah2::JointImpedanceConfig impedance(description);   // 0.8 on every active joint
for (std::size_t j = 0; j < description.active_joint_count; ++j) {
  const std::string& name = description.joint_names[description.active_joints[j]];
  if (name == "index_joint2") impedance.stiffness[j] = 0.5;
}
hand.set_controller_config(impedance);
```

| Field | Type | Default | Description |
|---|---|---|---|
| `stiffness` | `std::vector<double>` | all `0.8` | Stiffness per active joint, 0 to 1. Length `active_joint_count` |
| `filter_enabled` | `bool` | `true` | Whether the target passes the low-pass filter |
| `cutoff_freq` | `double` | `10.0` | Cutoff frequency of the low-pass filter [Hz], 0 or more |

If the length of the `stiffness` field is not `active_joint_count`, the call throws E109. If a
`stiffness` value is non-finite or outside 0 to 1, it throws E107, and if the `cutoff_freq` value is
non-finite or negative, it throws E108. Read the values in effect with
`get_joint_impedance_config()`.

> [!TIP]
> The following examples run what this chapter describes, one file per controller.
>
> - [`05_max_effort.cpp`](../../cpp/examples/05_max_effort.cpp): raises the limit three times while
>   holding the same command and prints the measured current rising with the limit. It also shows a
>   value outside `[0, 2000]` being limited without an exception.
> - [`06_position_controller.cpp`](../../cpp/examples/06_position_controller.cpp): sends one step
>   input with the filter off and at two cutoff frequencies and prints the value sent to the robot
>   hand side by side, then shows a change smaller than the `deadband` value being ignored.
> - [`07_impedance_controller.cpp`](../../cpp/examples/07_impedance_controller.cpp): raises the
>   `stiffness` value of the index finger's j2 through 0.2, 0.5 and 1 while holding the same target
>   and prints the effort sent to the robot hand rising. Holding a finger back creates the
>   displacement that changes the value.

## 5. Command

### 5.1 Command types

The SDK divides commands into 5 structs, and you send one of them by passing it to
[`set_command()`](07_cpp_api_reference/hand.md#handset_command). `Idle` is an empty struct, and the other 4 each hold a single field named
`target`. For how long a command that you sent stays in effect, see
[6.5.3 Command lifetime](#53-command-lifetime).

| Command struct | `target` field | Input | Controller | Sent to actuators |
|---|---|---|---|---|
| [`Idle`](07_cpp_api_reference/types_command.md#idle) | none | none | none | Actuator effort `0` |
| [`JointPositionCommand`](07_cpp_api_reference/types_command.md#jointpositioncommand) | `std::vector<double>`, `active_joint_count` values | Joint position [rad] | Joint position | Actuator position |
| [`JointImpedanceCommand`](07_cpp_api_reference/types_command.md#jointimpedancecommand) | `std::vector<double>`, `active_joint_count` values | Joint position [rad] | Joint impedance | Actuator effort |
| [`ActuatorPositionCommand`](07_cpp_api_reference/types_command.md#actuatorpositioncommand) | `std::vector<double>`, `actuator_count` values | Actuator position [encoder count] | none | Actuator position |
| [`ActuatorEffortCommand`](07_cpp_api_reference/types_command.md#actuatoreffortcommand) | `std::vector<double>`, `actuator_count` values | Actuator effort [0.1% of the rated current] | none | Actuator effort |

Build the 4 commands that have a `target` field from the
[`HandDescription`](07_cpp_api_reference/types_description.md#handdescription). They have no default
constructor, and the constructor fills the `target` field with as many `0` values as the table above
gives. On Gen2 and Gen2B both lengths are 16, and the 4 thumb entries come first, then 3 entries for
each of the other fingers. [1.2 Joints and actuators](01_specification.md#2-joints-and-actuators)
gives the name and the order at each index.

The following examples fill in a value for each command and send it. `description` is the
`HandDescription` that `hand.get_description()` returned, and the `target` values of the joint
commands are a posture written in the active joint order of Gen2 and Gen2B.

`Idle` has no `target` field. It keeps the actuators enabled while it sends an effort of `0`, so a
joint resists when an external force moves it. To remove the torque completely, use
[`stop()`](07_cpp_api_reference/hand.md#handstop). The following example passes the empty struct.

```cpp
ah2::Idle idle;
hand.set_command(idle);
```

The `target` of a `JointPositionCommand` is in rad.

```cpp
ah2::JointPositionCommand joint_position(description);
joint_position.target = {
    0.20,  0.35,  0.10, 0.25,   // thumb   j0 j1 j2 j3
    0.08,  0.45,  0.30,         // index   j1 j2 j3
    0.04,  0.55,  0.40,         // middle
   -0.04,  0.65,  0.50,         // ring
   -0.08,  0.75,  0.60};        // baby
hand.set_command(joint_position);
```

The `target` of a `JointImpedanceCommand` is also in rad. If you pass the same `target` as a
`JointImpedanceCommand` instead of a `JointPositionCommand`, the SDK sends an actuator effort rather
than an actuator position.

```cpp
ah2::JointImpedanceCommand joint_impedance(description);
joint_impedance.target = {
    0.20,  0.35,  0.10, 0.25,   // thumb   j0 j1 j2 j3
    0.08,  0.45,  0.30,         // index   j1 j2 j3
    0.04,  0.55,  0.40,         // middle
   -0.04,  0.65,  0.50,         // ring
   -0.08,  0.75,  0.60};        // baby
hand.set_command(joint_impedance);
```

The `target` of an `ActuatorPositionCommand` is in encoder counts, and it does not pass through a
controller. The following values are the result of converting the `target` of the
`JointPositionCommand` above on Gen2 with
[`ik_joint_to_actuator()`](07_cpp_api_reference/hand_kinematics.md#ik_joint_to_actuator), so they
describe the same posture. Gen2B has different kinematics, so its result differs.

```cpp
ah2::ActuatorPositionCommand actuator_position(description);
actuator_position.target = {
    26807, 85281, 104262, 26122,  // thumb   a0 a1 a2 a3
    53624, 46021, 17926,          // index   a1 a2 a3
    64675, 60874, 26471,          // middle
    74746, 78547, 36058,          // ring
    87557, 95153, 46702};         // baby
hand.set_command(actuator_position);
```

The `target` of an `ActuatorEffortCommand` is in units of 0.1% of the rated current. The sign carries
the direction, and the SDK limits the value to ±`max_effort` before it sends the value. The
following example sends `300`, which corresponds to 30%, to every actuator.

```cpp
ah2::ActuatorEffortCommand actuator_effort(description);
actuator_effort.target.assign(description.actuator_count, 300.0);
hand.set_command(actuator_effort);
```

The joint and the actuator at the same index do not correspond to each other.
[6.6 Kinematics](#6-kinematics) covers the conversion between the two spaces.

### 5.2 Validation and clamp

`set_command()` checks the length of the `target` field, checks the state, checks the values, adjusts
the `target` when the command is a position command, and then applies the command. The first three
checks reject the command, and the last stage changes the values and lets the command through.

If the length of the `target` field differs from the `HandDescription` of the hand, `set_command()`
throws an E109 exception whatever the lifecycle is, and keeps the previous command. The
`rejected_command_count` value does not grow in that case.

```text
[right] [E109] cannot set command: target has 21 values, expected 16
```

#### 5.2.1 Rejected by state

The SDK applies a command when the `lifecycle` is `Running` and the `homing_state` is `Succeeded`.
Otherwise it does not apply the command and throws an exception.

| State | Exception |
|---|---|
| `lifecycle` is `Disconnected` | E202 |
| `lifecycle` is `Connected`, including before `run()` confirms the enable | E204 |
| `lifecycle` is `Running` and `homing_state` is not `Succeeded` | E205. `Idle` passes |
| `lifecycle` is `Faulted` | The code of the event that made the hand `Faulted` |

#### 5.2.2 Rejected by value

The SDK does not apply a command that fails the value check, and **it keeps sending the previous
command instead.** One of the following two conditions causes that.

- The `target` holds a NaN or an Inf.
- The `target` of an `ActuatorPositionCommand` falls outside the `int32` range.

A failed value check does not throw an exception. The `rejected_command_count` value of
[`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics) grows by 1 and the SDK writes
a warning log. It writes the log once while the bad values continue, and it writes a new one if the
values go bad again after a valid value arrives.

The application should check whether the `target` is finite right after it computes the `target`.

#### 5.2.3 Workspace clamp

For a joint command that passes the value check, the SDK projects the `target` into the reachable
range of each finger and then applies the command. Call
[`clamp(const HandDescription&)`](07_cpp_api_reference/types_command.md#jointpositioncommandclamp)
yourself only when you need to see the result of that projection before you send the command.
`clamp(const HandDescription&)` projects the `target` field into the range of the model of the
`HandDescription` that it receives, and throws an E109 exception if the length differs.

```cpp
command.clamp(hand.get_description());   // checks the projection in advance
```

[Joint limits](12_workspace_limits.md) describes the range model.

The SDK does not project an `ActuatorPositionCommand`. It does raise a `target` below `1000` to
`1000` before it sends the command, so an actuator is not pushed against the hard stop that homing
took as the origin.

> [!IMPORTANT]
> The clamp checks the reachable range only. It does not check self-collision, surrounding objects,
> cables, or the payload. The application must apply its own limits on collision, velocity, and
> force.

### 5.3 Command lifetime

A command stays in effect until the next `set_command()` call, but it becomes invalid once the hand
leaves `Running`. [`stop()`](07_cpp_api_reference/hand.md#handstop), [`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect),
[`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) from `Faulted`, and a failed `run()`
or `home()` reset the command to `Idle`. When the hand returns to `Running`, it starts from the
command in the table below, so you must send the posture that you need again after the hand is back
in `Running`.

| Path into `Running` | First command applied |
|---|---|
| [`run()`](07_cpp_api_reference/hand.md#handrun) | An `ActuatorPositionCommand` that holds the measured position at the moment of the enable |
| Homing succeeds | An `ActuatorPositionCommand` that holds every actuator at encoder count `1000` |

The SDK fills in these two commands so that the posture does not collapse suddenly. While one of
them is in effect, the `commanded.source` field is `Internal`
([6.7.4.1 What controlled the robot hand](#741-what-controlled-the-robot-hand-source)), and a
`set_command()` call replaces it with the command that you pass.

> [!TIP]
> The following examples run what this chapter describes, one file per command type.
>
> - [`08_idle.cpp`](../../cpp/examples/08_idle.cpp): runs `Idle` and then `stop()` and prints the
>   difference in measured current and velocity, then shows which command the hand starts from when
>   it leaves `Running` and comes back.
> - [`09_joint_position.cpp`](../../cpp/examples/09_joint_position.cpp): sends a good `target`, a
>   `target` past the reachable range, and a `target` with a NaN in it, to show that only one of the
>   three checks throws.
> - [`10_joint_impedance.cpp`](../../cpp/examples/10_joint_impedance.cpp): sends the same 16 values
>   through each command struct and prints how the `setpoint_mode` and `setpoint` fields differ.
> - [`11_actuator_position.cpp`](../../cpp/examples/11_actuator_position.cpp): builds a `target` by
>   offsetting the measured counts, then shows the `target` reaching the value sent to the robot hand
>   on the first cycle and the `int32` range check.
> - [`12_actuator_effort.cpp`](../../cpp/examples/12_actuator_effort.cpp): flips the sign to print
>   the direction changing, then sends a value above the limit to show which value applies.

## 6. Kinematics

The kinematics functions are free functions that convert between joint space and actuator space.
You can call them without a [`Hand`](07_cpp_api_reference/hand.md#hand), so use them to check a target before you send a command,
or to convert recorded encoder values into joint angles later.

### 6.1 Conversion functions

There are two conversion functions, one for forward kinematics and one for inverse kinematics, and
their input and output units are the reverse of each other. Both take the hand model you put into
`HandConfig` as their first argument, and the lengths of their input and output follow the
[`HandDescription`](07_cpp_api_reference/types_description.md#handdescription) of that model.

| Function | Input | Output |
|---|---|---|
| [`fk_actuator_to_joint()`](07_cpp_api_reference/hand_kinematics.md#fk_actuator_to_joint) | `HandModel`, `std::vector<int>` encoder count, `actuator_count` values | `std::vector<double>` rad, `joint_count` values |
| [`ik_joint_to_actuator()`](07_cpp_api_reference/hand_kinematics.md#ik_joint_to_actuator) | `HandModel`, `std::vector<double>` rad, `active_joint_count` values | `std::vector<int>` encoder count, `actuator_count` values |

The following example converts a target into an actuator position and then converts it back into
joint angles. Both functions return the result as a new `std::vector`.

```cpp
const std::vector<int>    encoder = ah2::ik_joint_to_actuator(config.hand_model, command.target);
const std::vector<double> joints  = ah2::fk_actuator_to_joint(config.hand_model, encoder);
```

To convert every cycle, use the overload that takes an output argument. When the output vector
already has the right length, the function reuses its storage, so the calls after the first one do
not allocate.

```cpp
std::vector<int>    encoder;   // made once, outside the loop
std::vector<double> joints;

// every cycle
ah2::ik_joint_to_actuator(config.hand_model, command.target, encoder);
ah2::fk_actuator_to_joint(config.hand_model, encoder, joints);
```

If the input has the wrong length, both functions throw an E109 exception and leave the output
argument unchanged. If the `hand_model` argument holds a value that `HandModel` does not define, they
throw an E103 exception.

```text
[E109] cannot compute kinematics: encoder has 15 values, expected 16
```

The SDK fills the `get_state().joints.position_rad` field with `fk_actuator_to_joint()`. If you pass
the same encoder values yourself, you get the same result.

### 6.2 Active and passive joints

The active joints are the joints whose angles you set with a command, and the passive joints are the
joints that you cannot set. The inverse kinematics input holds the `active_joint_count` active joints
and the forward kinematics output holds `joint_count` entries including the passive ones, so the two
functions differ in the length of their input and output. On Gen2 and Gen2B the lengths are 16 and 21.

The `active_joints` field of the `HandDescription` holds the joint index of each active joint. The
following example picks the active joints out of a forward kinematics result to build a command.

```cpp
const ah2::HandDescription& description = ah2::get_description(config.hand_model);
const std::vector<double> joints = ah2::fk_actuator_to_joint(config.hand_model, encoder);

ah2::JointPositionCommand command(description);
for (std::size_t j = 0; j < description.active_joint_count; ++j) {
  command.target[j] = joints[description.active_joints[j]];
}
```

The `passive_joints` field holds the indices of the passive joints, and the `joint_names` field holds
the name at each index.

> [!IMPORTANT]
> If you assign the forward kinematics result to the `target` field of a command as it is, the
> lengths differ and `set_command()` throws an E109 exception. If you copy only the first
> `active_joint_count` entries, the SDK does not reject the command, but the joints from the finger
> after the thumb onward are out of place, and the SDK sends a command that does not match the posture
> that you intended. Pick the entries through the `active_joints` field as in the example above.

> [!TIP]
> The following example runs what this chapter describes.
>
> - [`13_kinematics.cpp`](../../cpp/examples/13_kinematics.cpp): converts a target to actuators and
>   back to joints and prints the round-trip deviation. It prints the same comparison made against
>   the first 16 entries as well, which gives the difference between the two index spaces as a
>   number. The conversion half runs without a robot hand.

## 7. HandState

[`HandState`](07_cpp_api_reference/types_state.md#handstate) gathers the values that the SDK reads from the robot hand into one struct, and
[`get_state()`](07_cpp_api_reference/hand.md#handget_state) returns it. The call is a single line.

```cpp
const ah2::HandState state = hand.get_state();
```

The value-returning `get_state()` allocates new arrays on every call. In a loop that reads every
cycle, build a `HandState` once from the
[`HandDescription`](07_cpp_api_reference/types_description.md#handdescription) and fill it with the
`get_state()` that takes an output argument. When the lengths already match, the call copies the
elements only and does not allocate. A `HandState` that was default-constructed or built at another
model's lengths gets its lengths on the first call.

```cpp
ah2::HandState state(hand.get_description());   // made once, outside the loop

// every cycle
hand.get_state(state);
```

| Field | Type | Description |
|---|---|---|
| `timestamp` | `std::int64_t` | The time of that cycle |
| `actuators` | [`ActuatorState`](07_cpp_api_reference/types_state.md#actuatorstate) | Position, velocity and current of each actuator |
| `joints` | [`JointState`](07_cpp_api_reference/types_state.md#jointstate) | Angle, velocity and estimated torque of each joint |
| `tactile` | [`TactileState`](07_cpp_api_reference/types_state.md#tactilestate) | Tactile sensor values |
| `commanded` | [`CommandedState`](07_cpp_api_reference/types_state.md#commandedstate) | The command of this cycle and the value sent to the actuators |

The `timestamp` field is in `CLOCK_REALTIME` epoch ns, and `0` means there is no value yet. It is for
lining up with a rosbag. To measure the period, use the `loop_health.period_ms` field of
[`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics). To judge how old a snapshot
is, the application should record the monotonic time at which it called `get_state()`.

`get_state()` and [`get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics) each read
the latest buffer separately. One cycle can pass between the two calls, so reuse the result of a
single read when you compare values from both. In `Faulted`, `get_state()` returns the values from
the moment the control and communication loop stopped. So does `get_diagnostics()`, except for the
fields that hold the value at the moment of the call ([6.8 Diagnostics](#8-diagnostics)).

### 7.1 ActuatorState

The `actuators` field holds the measured values of each actuator. Each array holds `actuator_count`
values in the order of the `actuator_names` field. The array order of Gen2 and Gen2B is in
[1.2.3 Actuators](01_specification.md#23-actuators).

| Field | Type | Unit |
|---|---|---|
| `actuators.position_count` | `std::vector<std::int32_t>` | encoder count |
| `actuators.velocity_rpm` | `std::vector<std::int32_t>` | rpm |
| `actuators.current_mA` | `std::vector<std::int16_t>` | mA |

### 7.2 JointState

The `joints` field holds the actuator values carried into joint space through the kinematics. Each
array holds `joint_count` entries including the passive joints (21 on Gen2 and Gen2B), in the order
of the `joint_names` field. The joint position figure and the array order are in
[1.2 Joints and actuators](01_specification.md#2-joints-and-actuators), and
[6.6 Kinematics](#6-kinematics) covers the conversion between the two spaces.

| Field | Type | Unit |
|---|---|---|
| `joints.position_rad` | `std::vector<double>` | rad |
| `joints.velocity_rad_s` | `std::vector<double>` | rad/s |
| `joints.effort_Nm` | `std::vector<double>` | N·m |

> [!IMPORTANT]
> The `joints.effort_Nm` field is the joint torque estimated from the actuator current with the
> motor torque constant. It does not account for losses or friction in the actuators, and it is NaN
> on the passive joint4.

### 7.3 TactileState

The `state.tactile` field holds the taxel values of the fingers and the palm. It holds the raw
values that the sensor sends in `std::int32_t`, so it carries no unit and no normalization. When a
tactile bias is set, the field holds the difference from the bias instead of the raw value.

You read the values one area at a time. Choose the area with a
[`TactileArea`](07_cpp_api_reference/types_description.md#enum-tactilearea) value (`Thumb`, `Index`,
`Middle`, `Ring`, `Baby` or `Palm`). The `tactile_areas` field of the `HandDescription` lists the
areas that the hand has. The following example prints every area of the hand with its name.

```cpp
const ah2::HandDescription& description = hand.get_description();
const ah2::HandState state = hand.get_state();

for (ah2::TactileArea area : description.tactile_areas) {
  std::printf("%-6s", ah2::to_string(area));
  for (std::int32_t value : state.tactile[area]) {
    std::printf(" %6d", value);
  }
  std::printf("\n");
}
```

Read one taxel by its area and its index inside the area. You can also choose a finger area with a
[`Finger`](07_cpp_api_reference/types_description.md#enum-finger) value, which reads the same values
as the area of the same name.

```cpp
const std::int32_t value = state.tactile[ah2::TactileArea::Index][7];   // taxel 7 of the index finger
const std::int32_t same  = state.tactile[ah2::Finger::Index][7];        // the same taxel
```

On Gen2 and Gen2B each finger area has 17 taxels and the `Palm` area has 58, 143 in all
(`taxel_count`). The taxel number figure and how it maps to the indices inside each area are in
[1.3 Tactile sensors](01_specification.md#3-tactile-sensors).

`state.tactile[area]` returns [`Taxels`](07_cpp_api_reference/types_state.md#taxels), a read-only
view of that area, and you read the view with `size()`, `[]` and a range-for loop.

| What you read | Result |
|---|---|
| An area that the hand has | A view as long as that area's taxel count |
| An area that the hand does not have | An empty view. `size()` is `0` and a range-for loop runs 0 times |
| An index at or past the area's taxel count | An E110 exception |

```text
[E110] cannot read tactile: Index has 17 taxels, asked for 17
```

To read every taxel once regardless of area, put the `state.tactile` field into a range-for loop, as
in `for (std::int32_t value : state.tactile)`. The loop reads `taxel_count` values in
`tactile_areas` order.

A view points into the buffer of the `HandState`, so it stays valid while that `HandState` exists,
and it becomes invalid when you assign to or move that `HandState` or when `get_state(state)` changes
its lengths. For the same reason, code that selects a tactile area from a temporary `HandState`, such as
`hand.get_state().tactile[ah2::TactileArea::Index][7]`, does not compile, so keep the `HandState` in a
variable and read from it.

Within one `HandState`, the tactile areas can be up to one tactile frame period apart in time,
because each tactile frame arrives on its own. The `HandState` has one time, the `timestamp` field.

The SDK does not offer a threshold for deciding contact. Set the values without contact as the
tactile bias and watch the difference from the bias.

```cpp
// Call this while nothing touches the robot hand
hand.set_tactile_bias();

// The bias applies from the next cycle, so read after one cycle
std::this_thread::sleep_for(std::chrono::milliseconds(10));
const ah2::HandState state = hand.get_state();            // the tactile field holds the difference from the bias
const ah2::TactileState bias = hand.get_tactile_bias();   // the values being subtracted
```

| Call | Result |
|---|---|
| [`set_tactile_bias()`](07_cpp_api_reference/hand.md#handset_tactile_bias) | Requests the bias and returns at once. The raw values of the next cycle become the bias |
| [`reset_tactile_bias()`](07_cpp_api_reference/hand.md#handreset_tactile_bias) | Requests the reset and returns at once. The bias is `0` from the next cycle |
| [`get_tactile_bias()`](07_cpp_api_reference/hand.md#handget_tactile_bias) | Returns the values being subtracted. All `0` when no bias is set |

From the cycle the bias applies, the `state.tactile` field holds each taxel as its raw value minus
the bias, and the result can be negative. When the bias applies, the log records a
`tactile bias set` line. The bias stays until you call `reset_tactile_bias()`, and it remains after
`clear_fault()` and `disconnect()`.

You can call `set_tactile_bias()` and `reset_tactile_bias()` in `Connected` and `Running`, and
neither needs torque. The SDK rejects them with E202 in `Disconnected`, and with the code of the
event that made the hand `Faulted` in `Faulted`.

> [!NOTE]
> The bias comes from one cycle, so it includes the noise of that moment. Temperature and a long
> grasp also move the values, so an application that runs for a long time should call
> `set_tactile_bias()` again whenever nothing is in contact.

### 7.4 CommandedState

The `commanded` field holds the last command received and the value that the SDK converted from
that command and sent to the actuators in this cycle.

| Field | Type | Description |
|---|---|---|
| `commanded.command_mode` | [`CommandMode`](07_cpp_api_reference/types_command.md#enum-commandmode) | The kind of the last command received |
| `commanded.target` | `std::vector<double>` | The `target` of the last command received. Its length is `active_joint_count` for a joint command, `actuator_count` for an actuator command, and `0` for `Idle` |
| `commanded.setpoint_mode` | [`SetpointMode`](07_cpp_api_reference/types_state.md#enum-setpointmode) | The kind of the `setpoint` value |
| `commanded.setpoint` | `std::vector<double>` | The value converted from the command and sent to the actuators (an actuator position or effort). Length `actuator_count` |
| `commanded.source` | [`CommandSource`](07_cpp_api_reference/types_state.md#enum-commandsource) | What controlled the robot hand in this cycle |

#### 7.4.1 What controlled the robot hand (`source`)

The `source` field tells what controlled the actuators in this cycle. The Command applied column of
the table tells whether the command received through `set_command()` was applied in that cycle.

| `source` | Command applied | When |
|---|---|---|
| `Command` | Yes | `Running`, homing complete, and a command received through `set_command()` |
| `Internal` | No | Confirming a quick stop, during or before homing, or the SDK's position hold after `run()` or homing ([6.5.3 Command lifetime](#53-command-lifetime)) |
| `None` | No | `Connected` or `Faulted`, including while `clear_fault()` clears the errors |

In a cycle whose `source` value is not `Command`, the `command_mode` field keeps the kind of the
command, the `setpoint_mode` field is `None`, and the `target` and `setpoint` fields are all NaN.

#### 7.4.2 Command and setpoint (`target`·`setpoint`)

In a cycle that applied the command (the `source` value is `Command`), the fields hold the following
values for each kind of command.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/command/command_flow_dark.svg">
  <img src="../assets/command/command_flow.svg" alt="The controller that each command kind passes through and the value sent to the actuators">
</picture>

| Command sent | `command_mode` | `target` | `setpoint_mode` | `setpoint` |
|---|---|---|---|---|
| [`JointPositionCommand`](07_cpp_api_reference/types_command.md#jointpositioncommand) | `JointPosition` | Active joint angles projected into the joint range [rad] | `ActuatorPosition` | Actuator positions [encoder count] |
| [`JointImpedanceCommand`](07_cpp_api_reference/types_command.md#jointimpedancecommand) | `JointImpedance` | Active joint angles projected into the joint range [rad] | `ActuatorEffort` | Actuator efforts [0.1% of rated current] |
| [`ActuatorPositionCommand`](07_cpp_api_reference/types_command.md#actuatorpositioncommand) | `ActuatorPosition` | Actuator positions [encoder count] | `ActuatorPosition` | Actuator positions [encoder count] |
| [`ActuatorEffortCommand`](07_cpp_api_reference/types_command.md#actuatoreffortcommand) | `ActuatorEffort` | Actuator efforts [0.1% of rated current] | `ActuatorEffort` | Actuator efforts [0.1% of rated current] |
| [`Idle`](07_cpp_api_reference/types_command.md#idle) | `Idle` | Empty | `ActuatorEffort` | All `0` |

- The `target` field is in active joint order for a joint command, and in actuator order for the
  others. The `setpoint` field is in actuator order.
- The SDK projects a joint command into the per-finger [joint range](12_workspace_limits.md).
- For an actuator that reports an error or has not enabled, the `setpoint` is the measured position
  or an effort of `0` ([6.8.1 Actuator errors](#81-actuator-errors)).
- The rated current is 400 mA, and an effort of `1000` is 100%.
- How a command becomes the value sent to the robot hand is in [6.5.1 Command types](#51-command-types).

The following example reads the actuator position sent to the robot hand and computes the error
against the measured position.

```cpp
if (state.commanded.setpoint_mode == ah2::SetpointMode::ActuatorPosition) {
  const double error = state.commanded.setpoint[0] - state.actuators.position_count[0];
}
```

When you check the tracking, compare values from the same space. The `setpoint` field, while
`setpoint_mode` is `ActuatorPosition`, pairs with the `state.actuators.position_count` field.
Subtracting an encoder count from the `target` value of a joint command, which is in rad, means
nothing.

The effort values have no such pair. While `setpoint_mode` is `ActuatorEffort`, the `setpoint` value
is in units of 0.1% of the rated current and the measured `actuators.current_mA` field is in mA, so
you cannot compare the two values directly.

> [!TIP]
> The following examples run what this chapter describes.
>
> - [`14_read_state.cpp`](../../cpp/examples/14_read_state.cpp): prints the fields in turn to show
>   the `setpoint_mode` field being `None` before `run()` and the two calls reading their buffers
>   separately.
> - [`15_tactile.cpp`](../../cpp/examples/15_tactile.cpp): takes the bias with `set_tactile_bias()`
>   while nothing is in contact, then prints the difference from it per finger and palm region. It
>   applies no torque.

## 8. Diagnostics

[`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics) gathers the state of the robot hand and of the control and communication loop into one
struct, and [`get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics) returns it. The call is a single line.

```cpp
const ah2::Diagnostics diagnostics = hand.get_diagnostics();
```

In a loop that reads every cycle, build a `Diagnostics` once, as with `HandState`, and fill it with
the `get_diagnostics()` that takes an output argument ([6.7 HandState](#7-handstate)). When the
lengths already match, the call does not allocate.

```cpp
ah2::Diagnostics diagnostics(hand.get_description());   // made once, outside the loop

// every cycle
hand.get_diagnostics(diagnostics);
```

The `alert` field is the SDK's summary of the other fields. Start monitoring or a display from
`alert` alone, and if it is not `None`, look for the cause in the fields below.

| `alert` | Condition |
|---|---|
| `Error` | `Faulted`, the actuator frames are lost, an actuator has an `issue` recorded, or an actuator lost its enable in `Running` |
| `Warn` | An actuator reports only an error code without an `issue`, the tactile frames are lost, or `loop_health.period_ms` is 3 ms or more |
| `None` | None of the conditions above |

In `Disconnected`, `alert` is always `None`. The `alert` field ignores the frames and the actuators
that `connection_mode` does not use.

While the control loop runs normally, each field holds the value in the Expected column. If a value
differs, see the section in the If not column.

| Field | Expected | If not |
|---|---|---|
| `lifecycle` | `Running` | If `Faulted`, [6.9.4 Recovering from Faulted](#94-recovering-from-faulted) |
| `homing_state` | `Succeeded` | [6.3 Homing](#3-homing) |
| `error_code` | `0` | The code of the event that made the hand `Faulted`. [Error messages](13_error_messages.md) |
| `actuator_health` | No `issue` and no error | [6.8.1 Actuator errors](#81-actuator-errors) |
| `link_health` | All near 2 ms | [6.8.2 Communication loss](#82-communication-loss) |
| `loop_health` | `period_ms` near 2 ms | Below |
| `rejected_command_count` | Does not grow | [6.5.2.2 Rejected by value](#522-rejected-by-value) |

One call mixes values from two moments.

- Values at the moment of the call: the `lifecycle`, `error_code`, `homing_state` and
  `rejected_command_count` fields and `issue`
- Values of the last cycle that the control loop published: the other fields
- In `Faulted`, the values stay fixed at the moment the control loop stopped, so you can read the
  state at the moment the hand became `Faulted` as it was. The log file also records the same values
  as a table ([8.5 Log record](08_cpp_logging.md#5-log-record)).

Check the state of the control loop through the 4 fields of `loop_health`.

| Field | Description |
|---|---|
| `loop_health.cycles` | The cumulative cycles of the control loop |
| `loop_health.deadline_misses` | The cumulative cycles whose compute time exceeded the target period (2 ms) |
| `loop_health.period_ms` | The average interval between cycle starts over the last second |
| `loop_health.compute_ms` | The compute time of the last cycle |

- The `loop_health.cycles` and `state.timestamp` fields grow every cycle while the hand is not
  `Faulted`, and both stop when it becomes `Faulted`. If the `timestamp` value is `0`, no valid state
  has arrived yet.
- When the `period_ms` value reaches 3 ms or more, `alert` becomes `Warn` and the SDK writes a
  warning log once.

Check whether the loop meets its period through the `deadline_misses` field. Watch the growth rate
over an interval rather than a momentary spike. Compute the growth rate from the increments of the
two values.

```text
miss_rate = Δdeadline_misses / Δcycles
```

The threshold depends on the CPU, the payload, the controller, and the risk that you accept, so the
SDK does not offer one.

### 8.1 Actuator errors

The `actuator_health` field holds an
[`ActuatorHealth`](07_cpp_api_reference/types_diagnostics.md#actuatorhealth) for each actuator, and
its length is `actuator_count`.

| Field | Description |
|---|---|
| `enabled` | Whether the actuator is in Operation Enabled. `false` is normal outside `Running` |
| `actuator_error_code` | The error that the actuator reports now ([`ActuatorErrorCode`](07_cpp_api_reference/types_diagnostics.md#enum-actuatorerrorcode)) |
| `issue` | The problem that the SDK recorded for that actuator ([`ActuatorIssue`](07_cpp_api_reference/types_diagnostics.md#enum-actuatorissue)). Cleared when `connect()`, `run()`, `home()` or `clear_fault()` starts |

The following example prints the actuators that have a problem.

```cpp
const ah2::HandDescription& description = hand.get_description();
const ah2::Diagnostics diagnostics = hand.get_diagnostics();

for (std::size_t i = 0; i < description.actuator_count; ++i) {
  const ah2::ActuatorHealth& actuator = diagnostics.actuator_health[i];
  if (actuator.issue != ah2::ActuatorIssue::None ||
      actuator.actuator_error_code != ah2::ActuatorErrorCode::None) {
    std::cerr << "actuator " << i << ": " << ah2::to_string(actuator.issue) << ", "
              << ah2::to_string(actuator.actuator_error_code) << '\n';
  }
}
```

The SDK treats an actuator that reports an error as follows.

- `alert`: `Warn` if the actuator has only an error code without an `issue`, `Error` once an `issue`
  is recorded
- Command: the SDK leaves an actuator that reports an error or has not enabled out of the command.
  It sends the measured position as the position and `0` as the effort, because sending position
  `0` would move the robot hand abruptly.
- Clear: the control loop keeps trying to clear the error of that actuator.
- Stop: the `hand_safety_policy` field decides ([6.1.2.2 Safety policy](#122-safety-policy)). With the
  default `Safe`, the 3rd error in the current run or an error not cleared within 100 ms leads to
  quick stop → `Faulted`.
- Log: until then, each error goes to a warning log with its count, such as
  `actuator 2 OverCurrentError (0x2310), 1 of 3`.

[13.9.1 Actuator error codes](13_error_messages.md#91-actuator-error-codes) gives the fix for each
value, and [13.9.2 Actuator issues](13_error_messages.md#92-actuator-issues) covers when the SDK records
an `issue`.

For an actuator that the `disabled_actuators` field names, every field holds its default (`false`,
`None`, `None`). Record that list alongside the diagnostics. Only then can you tell an actuator that
has no error because it is healthy from an actuator that the SDK does not monitor.

### 8.2 Communication loss

The SDK measures the arrival interval of each frame from the robot hand and puts it in the
`link_health` field. The `link_health` field is a `std::vector<float>`, and its order and frame names
follow the `frame_names` field of the
[`HandDescription`](07_cpp_api_reference/types_description.md#handdescription).

| `frame_names` value (Gen2 and Gen2B) | Frames |
|---|---|
| `position` · `velocity` · `current` · `status_word` | The 4 actuator frames |
| `thumb` · `index` · `middle` · `ring` · `baby` | The 5 finger tactile frames |
| `palm1_upper` · `palm1_lower` · `palm2` | The 3 palm tactile frames |

The following example prints the name and the value of each frame.

```cpp
for (std::size_t i = 0; i < description.frame_names.size(); ++i) {
  std::printf("%s %.2f\n", description.frame_names[i].c_str(), diagnostics.link_health[i]);
}
```

| Value | Meaning |
|---|---|
| Positive | The average interval over the last second (ms). Near 2 ms when normal |
| `0` | Has not arrived once in this connection |
| `-1` | Taken as lost because it has not arrived for 100 ms |

The SDK also takes a frame that has not arrived once within 1 second after the connection as lost,
and writes a warning log. When a frame is lost, the SDK does the following.

| Lost frame | Action |
|---|---|
| Actuator frame | `Faulted` (E403). The same in `Connected` |
| Tactile frame, `tactile_safety_policy` is `StrictSafe` and the hand is `Running` | Quick stop → `Faulted` (E403) |
| Tactile frame, otherwise | Warning log |

- If the actuator frames are lost or the SDK cannot send a frame (E404), the SDK sends nothing,
  because it cannot know whether a frame that it sends reaches the robot hand. The actuators may then
  hold the last command that they received.
- `Faulted` does not clear on its own even after communication comes back. Call
  [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault)
  ([6.9.4 Recovering from Faulted](#94-recovering-from-faulted)).

### 8.3 Diagnostic record

The SDK writes the `Diagnostics` at the moment the hand becomes `Faulted`, and at the moment of a failure
whose cause lies outside the application code (E3xx or above), to the log file as a table
([8.5 Log record](08_cpp_logging.md#5-log-record)). When the application keeps its own diagnostic
record, record the following items at the same moment so that you can trace a cause later.

- The `state.timestamp` field and the monotonic time of the read
- The position, the velocity, and the current of [`ActuatorState`](07_cpp_api_reference/types_state.md#actuatorstate)
- The position of [`JointState`](07_cpp_api_reference/types_state.md#jointstate)
- The whole `state.commanded` field
- The whole `Diagnostics` that you read alongside it
- The settings that [`get_max_effort()`](07_cpp_api_reference/hand.md#handget_max_effort),
  [`get_joint_position_config()`](07_cpp_api_reference/hand.md#handget_joint_position_config) and
  [`get_joint_impedance_config()`](07_cpp_api_reference/hand.md#handget_joint_impedance_config) return

A single `Diagnostics` call mixes two moments, so align records with the `state.timestamp` field and
the monotonic time rather than with the cycle number.

Record the `setpoint` field together with the `setpoint_mode` field. The unit of the `setpoint` value
depends on `setpoint_mode`, and `None` in `setpoint_mode` means that the cycle did not apply the
command and that no value converted from the command exists. If you record the NaN `setpoint` value
of such a cycle as `0`, you cannot tell it from a zero-torque command.

> [!TIP]
> The following example runs what this chapter describes.
>
> - [`16_diagnostics.cpp`](../../cpp/examples/16_diagnostics.cpp): a monitor that only reads and
>   prints the diagnostic values. It refreshes the `alert` and `loop_health` fields, the rate over
>   each interval, and the `issue` and error code of each actuator, and on exit it prints the record
>   items of 8.3 in one block. It applies no torque, so you can run it alongside another program.

## 9. Error handling

This chapter covers how you notice that an SDK call failed, how you resume control after that, and
how the robot hand stops when the program ends. A call failure here means that a call such as
`connect()`, `run()` or `home()` could not finish the action that it requested, and the SDK always
reports it with an exception.

The figure below shows how the exception, the `lifecycle` and the log reach the application from the two
places an error starts: a call from the application, and a fault on the robot hand or the CAN link.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/error_handling/error_handling_dark.svg">
  <img src="../assets/error_handling/error_handling.svg" alt="How the exception, the lifecycle and the log reach the application from the two places an error starts">
</picture>

Tell apart these three, which have similar names.

| Kind | What it is | Observed by | Section |
|---|---|---|---|
| Call failure | A call could not finish the action that it requested | An exception | 9.1 to 9.3 |
| `Faulted` | The state in which an error has made the SDK stop communication and control | The `lifecycle` value | [6.9.4 Recovering from Faulted](#94-recovering-from-faulted) |
| Actuator error | An error that an actuator reports. It leads to `Faulted` depending on `hand_safety_policy` | `actuator_health` | [6.8.1 Actuator errors](#81-actuator-errors) |

A command that the SDK did not apply because its values were invalid is not an exception either. You
see it through the `rejected_command_count` value and a warning log
([6.5.2.2 Rejected by value](#522-rejected-by-value)).

### 9.1 Exception

[`Exception`](07_cpp_api_reference/types_error.md#exception--stdruntime_error) inherits from
`std::runtime_error` and carries an error code. Its `what()` is the message with the side of the
robot hand and the error code in front.

The following example reads the code and the reason from an exception.

```cpp
try {
  hand.run();
} catch (const ah2::Exception& error) {
  const std::uint16_t code = error.code();          // the error code, 202 for E202
  const char* reason       = error.what();          // "[right] [E202] cannot run hand: not connected"
  const bool reconnect     = ah2::can_reconnect(error); // whether reconnecting may fix this failure

  // the application decides what to do with the three values. 9.3 Recovery patterns has the structures
}
```

- Code: [Error messages](13_error_messages.md) gives the cause and fix of each code, and
  [13.1.2 Code ranges](13_error_messages.md#12-code-ranges) gives what the hundreds digit tells you to
  check. Compare against the constants in
  [`error_code`](07_cpp_api_reference/types_error.md#namespace-error_code).
- Reconnect: [`can_reconnect()`](07_cpp_api_reference/types_error.md#can_reconnect) returns `true` for E3xx,
  E401, E403 and E404. These are failures, such as in the CAN settings of the PC or in
  communication, that reconnecting may fix after you resolve the cause. Any other failure either
  fails again for the same reason or moves a finger when retried, so a person must check the cause.
- Log: the SDK writes a failure whose cause lies outside the application code, such as CAN setup,
  communication or an actuator (E3xx or above), to the log file at the debug level. The default console
  level (`Info`) does not show it ([8.1 Sinks](08_cpp_logging.md#1-sinks)), so write `what()` to the
  application log one time in the catch block.
- Recovery: decide the procedure by the lifecycle, not by the code. If
  [`get_lifecycle()`](07_cpp_api_reference/hand.md#handget_lifecycle) returns `Faulted` after the
  exception, follow [6.9.4 Recovering from Faulted](#94-recovering-from-faulted).

### 9.2 Detecting a failure

There are two paths that detect a failure, and each path detects a different kind of failure.

| Path | Detects |
|---|---|
| An exception | A function that the application called has failed |
| [`get_lifecycle()`](07_cpp_api_reference/hand.md#handget_lifecycle) or the `alert` of `Diagnostics` | The control and communication loop has made the hand `Faulted` on its own |

The following events make the hand `Faulted` after a call has returned. The control loop judges all
of them.

- The actuator frames do not arrive for 100 ms (E403), or the tactile frames are lost in `Running`
  while `tactile_safety_policy` is `StrictSafe` (E403)
- The SDK cannot send a frame (E404)
- The actuator error limit (E507) or the clear time limit (E506) under `hand_safety_policy`
- An internal error in the control loop (E602)

Keep the following in mind when you watch for them.

- These events do not become an exception until your next call. You must read the `lifecycle`
  periodically to detect them in time. `get_lifecycle()`,
  [`get_state()`](07_cpp_api_reference/hand.md#handget_state) and `get_diagnostics()` do not throw
  even in `Faulted`, so you can use them to monitor.
- An exception does not mean that the hand became `Faulted`. If
  [`connect()`](07_cpp_api_reference/hand.md#handconnect) fails, the hand is `Disconnected`, and if
  [`run()`](07_cpp_api_reference/hand.md#handrun) or [`home()`](07_cpp_api_reference/hand.md#handhome)
  fails, it is `Connected`. The call failures that lead to `Faulted` are the ones in which the SDK
  cannot confirm the quick stop ([6.2.3.2 Confirmation failure](#232-confirmation-failure)).
- If another thread calls `stop()`, the hand moves from `Running` to `Connected` without an
  exception. The structure in 9.3.1, which checks the `lifecycle` every cycle, also picks up such a
  change.

### 9.3 Recovery patterns

The current lifecycle decides which stage your recovery starts from. You do not need to remember
the function that you called last.

| Lifecycle | Resume from |
|---|---|
| `Faulted` | `clear_fault()` ([6.9.4 Recovering from Faulted](#94-recovering-from-faulted)) |
| `Disconnected` | `connect()` |
| `Connected` | `run()` |
| `Running` | Send a command right away |

Every transition call blocks. While one waits, the control loop keeps running and the actuators hold
the last command, so nothing dangerous happens, but the calling thread stalls for as long as the
confirmation takes. [6.2.2 State transition calls](#22-state-transition-calls) lists the time of each
call.

Applications fall into three structures by who decides the lifecycle. In each of them, you catch
exceptions in one place.

| Pattern | Lifecycle owner | catch |
|---|---|---|
| [Self-managed](#931-self-managed-lifecycle) | The loop decides. It always holds `Running` | One inside the loop |
| [Externally managed](#932-externally-managed-lifecycle) | An outside caller decides. It receives `run`, `stop`, and `disconnect` requests | One in the request handler |
| [Exit on failure](#933-exit-on-failure) | Nobody decides. It calls in order and exits on failure | One that wraps the whole |

In the 3 examples, a name without the `ah2::` prefix marks a place that the application fills in,
and the declarations at the top of each example name the items that you need.

#### 9.3.1 Self-managed lifecycle

The self-managed structure checks the lifecycle every cycle, performs the stage that has not
completed, and then sends a command. On the first cycle the hand is `Disconnected`, so the same
switch also handles the initial connection.

The loop is responsible for holding the lifecycle at `Running`, and where the command comes from
does not matter. `next_command()` can be a trajectory that you fixed in the code, a recording that
you read from a file, or a target that a higher-level controller sent. If you receive it from a
higher level, account for the fact that communication with that level stops while the hand
recovers. If the higher level cannot tolerate that stop, the structure in 9.3.2 fits better.

The following example puts the lifecycle check and the command send in one loop. It continues to
the next cycle only on a failure that reconnecting may fix (`can_reconnect()` returns `true`), and it ends the
loop on any other failure.

```cpp
#include <cstdio>
#include <string>
#include <aidin_hand2/aidin_hand2.hpp>

namespace ah2 = aidin_hand2;

// ------------------------------ Application ---------------------------------
// how you build a target and how you keep the period differ per application

bool shutdown_requested()
{
  // check the shutdown signal and return it
  return false;
}

void next_command(ah2::JointPositionCommand& command)
{
  // fill command.target for this cycle. this example uses a fixed Gen2 and Gen2B posture
  command.target = {
      0.20,  0.35,  0.10, 0.25,   // thumb   j0 j1 j2 j3
      0.08,  0.45,  0.30,         // index   j1 j2 j3
      0.04,  0.55,  0.40,         // middle
     -0.04,  0.65,  0.50,         // ring
     -0.08,  0.75,  0.60};        // baby
}

void wait_next_period()
{
  // wait until the next period
}

// ------------------------------ Control loop --------------------------------

int main()
{
  try {
    ah2::HandConfig config{"can0", ah2::HandSide::Right, ah2::HandModel::Gen2};
    config.auto_home = true;   // run() also handles homing, and homes again after clear_fault()

    // when the manager leaves scope it destroys the hands that it owns. the destruction confirms
    // the quick stop and closes the connection, so you need not call stop() or disconnect()
    ah2::HandManager manager;
    ah2::Hand hand = manager.create(config);
    hand.set_max_effort(1000.0);   // this call ignores the lifecycle, so set it here

    // made once at the hand's lengths, and only its target is refilled every cycle
    ah2::JointPositionCommand command(hand.get_description());

    // the last reason printed, so a failure that repeats every cycle prints one time
    std::string last_error;

    // clear Faulted only after seeing a failure that can be retried
    bool retry_allowed = false;

    while (!shutdown_requested()) {
      try {
        switch (hand.get_lifecycle()) {
          case ah2::HandLifecycle::Faulted:
            if (!retry_allowed) break;   // set_command() below throws the cause code
            hand.clear_fault();
            hand.run();
            break;
          case ah2::HandLifecycle::Disconnected: hand.connect(); [[fallthrough]];
          case ah2::HandLifecycle::Connected:    hand.run();     break;
          case ah2::HandLifecycle::Running:      break;
        }
        next_command(command);
        hand.set_command(command);
        retry_allowed = false;
        last_error.clear();
      } catch (const ah2::Exception& error) {
        // an actuator, call order or SDK internal failure fails for the same reason every cycle,
        // so a person must check it
        if (!ah2::can_reconnect(error)) {
          std::fprintf(stderr, "%s\n", error.what());
          return 1;
        }
        // if you skip this cycle, the switch on the next cycle performs the remaining stages
        retry_allowed = true;
        if (last_error != error.what()) std::fprintf(stderr, "%s\n", error.what());
        last_error = error.what();
      }
      wait_next_period();
    }
  } catch (const ah2::Exception& error) {
    // the program could not start. either the config was rejected or the hand could not be created
    std::fprintf(stderr, "%s\n", error.what());
    return 1;
  }
  return 0;
}
```

The example is structured as follows.

- Two try blocks: the outer one covers a failure to start, so it exits. The inner one covers a
  failure during a run, so it continues to the next cycle when the failure can be retried. A
  repeating failure prints only when its reason changes.
- The first cycle that sees `Faulted`: the loop does not call `clear_fault()` right away. It first
  judges the cause code that `set_command()` throws with `can_reconnect()`. On an actuator error the loop
  ends, and on lost communication it starts from `clear_fault()` on the next cycle. This is because
  the hand can also become `Faulted` between two cycles.
- Why the switch sits inside the try: the same catch catches a failed recovery call, the same code
  handles the initial connection on the first cycle, and the switch picks up lifecycle changes that
  come without an exception ([6.9.2 Detecting a failure](#92-detecting-a-failure)).
- `get_lifecycle()` only reads one value, so calling it every cycle costs little.

#### 9.3.2 Externally managed lifecycle

In the externally managed structure, an outside caller issues the `run`, `stop`, and `disconnect`
requests as well. If the loop called `run()` on its own, it would cancel the `stop()` request that
the user issued, so do not use the switch from 9.3.1 here.

The following example takes an outside request and moves the lifecycle, and the user also issues the
recovery from `Faulted` with `ClearFault`.

```cpp
#include <cstdio>
#include <optional>
#include <string>
#include <vector>
#include <aidin_hand2/aidin_hand2.hpp>

namespace ah2 = aidin_hand2;

// ------------------------------ Application ---------------------------------
// how you receive a request and return a result depends on your transport

enum class Kind { Connect, Disconnect, Run, Stop, Home, ClearFault, Command };

struct Request {
  Kind kind;
  std::vector<double> target;   // used only when kind is Command, active joint angles [rad]
};

bool shutdown_requested()
{
  // check the shutdown signal and return it
  return false;
}

std::optional<Request> poll_request()
{
  // take one request that arrived from outside. return nullopt when there is none
  return std::nullopt;
}

void send_state(const ah2::Diagnostics& diagnostics)
{
  // publish the current state (alert, lifecycle, homing_state, error_code) to the client
}

void send_response(const Request& request, bool ok, const std::string& reason)
{
  // return the result of the request. on failure, reason carries the cause
}

void wait_next_period()
{
  // wait until the next period
}

// ------------------------------ Command loop --------------------------------

int main()
{
  try {
    ah2::HandConfig config{"can0", ah2::HandSide::Right, ah2::HandModel::Gen2};
    config.auto_home = false;   // let the user decide when homing runs

    // when the manager leaves scope it destroys the hands that it owns and confirms the quick stop
    ah2::HandManager manager;
    ah2::Hand hand = manager.create(config);

    // made once at the hand's lengths, and only its target changes with each request
    ah2::JointPositionCommand command(hand.get_description());

    while (!shutdown_requested()) {
      // the hand can become Faulted even while no request arrives, so keep publishing the state.
      // get_diagnostics() does not throw even in Faulted
      send_state(hand.get_diagnostics());

      if (auto request = poll_request(); request) {
        try {
          switch (request->kind) {
            case Kind::Connect:    hand.connect();                     break;
            case Kind::Disconnect: hand.disconnect();                  break;
            case Kind::Run:        hand.run();                         break;
            case Kind::Stop:       hand.stop();                        break;
            case Kind::Home:       hand.home();                        break;
            case Kind::ClearFault: hand.clear_fault();                 break;
            case Kind::Command:
              command.target = request->target;   // set_command() throws E109 for a wrong length
              hand.set_command(command);
              break;
          }
          send_response(*request, true, "");
        } catch (const ah2::Exception& error) {
          // return the reason without retrying. the user decides whether to try again
          send_response(*request, false, error.what());
        }
      }
      wait_next_period();
    }
  } catch (const ah2::Exception& error) {
    std::fprintf(stderr, "%s\n", error.what());
    return 1;
  }
  return 0;
}
```

#### 9.3.3 Exit on failure

The exit on failure structure wraps the whole program in one try, and it suits a program that runs
once and exits. It has no reason to recover, so it exits on failure. A calibration that only homes,
a diagnostic tool that reads the state once, and a test that replays a fixed posture all fit here.
On failure, fix the cause and run the program again.

The following example calls everything in order, from the logging setup to the shutdown. The AIDIN
Hand Gen2 actually moves, so change the `target` and the effort bound to match your environment.
[C++ logging](08_cpp_logging.md) covers the log settings.

```cpp
#include <chrono>
#include <cstdio>
#include <thread>
#include <aidin_hand2/aidin_hand2.hpp>

namespace ah2 = aidin_hand2;

int main()
{
  ah2::set_log_level(ah2::LogLevel::Info);
  ah2::set_log_directory("/var/log/my_robot");   // the log file folder. the default is ~/.aidin_hand/log

  // on the way out of main it destroys the hands that it owns and confirms the quick stop, so
  // no actuator stays under torque even on a path that an exception took
  ah2::HandManager manager;
  int exit_code = 0;

  try {
    ah2::HandConfig config{"can0", ah2::HandSide::Right, ah2::HandModel::Gen2};
    config.auto_home = true;

    ah2::Hand hand = manager.create(config);
    hand.connect();
    hand.set_max_effort(1000.0);
    hand.run();                          // homing finishes here as well

    ah2::JointPositionCommand command(hand.get_description());
    command.target = {
        0.20,  0.35,  0.10, 0.25,   // thumb   j0 j1 j2 j3
        0.08,  0.45,  0.30,         // index   j1 j2 j3
        0.04,  0.55,  0.40,         // middle
       -0.04,  0.65,  0.50,         // ring
       -0.08,  0.75,  0.60};        // baby
    hand.set_command(command);
    std::this_thread::sleep_for(std::chrono::seconds(1));
  } catch (const ah2::Exception& error) {
    std::fprintf(stderr, "%s\n", error.what());   // also write the reason to the console
    exit_code = 1;
  }

  ah2::flush_log();
  return exit_code;
}
```

### 9.4 Recovering from Faulted

Two functions move the hand out of `Faulted`:
[`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) and
[`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect). To control the robot hand again,
follow these steps.

1. Check the cause that made the hand `Faulted` through the `error_code` field, and resolve it with
   the fix in [Error messages](13_error_messages.md).
2. Call `clear_fault()`. On success the hand is `Connected`.
3. Call `run()`. If `auto_home=false`, you must also call
   [`home()`](07_cpp_api_reference/hand.md#handhome) before a command other than `Idle` passes.

```cpp
hand.clear_fault();   // Connected on success
hand.run();           // homing finishes here as well when auto_home=true
```

`clear_fault()` called in `Faulted` goes through the steps below in order. Whichever step fails, the
failed code becomes the new `error_code` and the hand stays `Faulted`.

| Step | Time limit | On failure |
|---|---|---|
| Close the connection → reconnect | 10 s | E3xx, E401, E601 or E203. Closes the connection |
| Clear `error_code` and `issue`, set `homing_state` to `NotRun`, set the command to `Idle` | none | none |
| Wait | 1 s | The code of an event that occurred meanwhile (for example, E403) or E203. Closes the connection |
| Clear actuator errors | 1 s | E501 or E506. Keeps the connection |

- E203 means that `disconnect()` on another thread interrupted the wait.
- Even on failure, `homing_state` stays `NotRun` and the command stays `Idle`. Resolve the cause and
  call `clear_fault()` again.
- The SDK does not clear `Faulted` on its own. To retry automatically, the application judges the
  failure with `can_reconnect()` and calls `clear_fault()`, as in 9.3.1.
- The `max_effort` value, the controller settings, and the tactile bias stay as they are.

`clear_fault()` called in `Connected` keeps the connection and clears only the actuator errors, and
`homing_state` stays as it is. Use it to clear the errors when the SDK rejects `run()` with E502.

### 9.5 When the program ends

The normal way to stop a robot hand in `Running` is to destroy the hand. When the `HandManager`
leaves scope, or when you call
[`destroy()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy) or
[`destroy_all()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy_all), the SDK confirms the
quick stop and then closes the connection. That is why the examples in 9.3 place the `HandManager`
outside the `try` or at the top of `main()`.

When the program ends without going through destruction, the SDK behaves as follows.

| How the program ends | What the SDK does |
|---|---|
| `exit()` with a hand not yet destroyed (for example, a static `HandManager`) | Closes the hand as destruction does: quick stop confirmation → disconnect |
| An uncaught exception (`std::terminate`), `quick_exit()` | Quick stop to the hands in `Running` → waits up to 100 ms → ends |
| A signal that the application does not handle | The signal table below |

At `connect()`, the SDK installs a handler for each signal below that the application has neither
installed a handler for nor blocked. The handler works as follows, so the program ends or stops as it
would without the SDK.

Quick stop to the hands in `Running` → waits up to 100 ms → restores the default action of the
signal → raises the same signal again

| Kind | Signal | After |
|---|---|---|
| Termination | `SIGHUP` `SIGINT` `SIGQUIT` `SIGPIPE` `SIGTERM` | The program ends |
| Suspension | `SIGTSTP` (`Ctrl-Z`) `SIGTTIN` `SIGTTOU` | The program stops. When `SIGCONT` resumes it, the hand is `Connected` and the handler is installed again |
| Crash | `SIGABRT` `SIGBUS` `SIGFPE` `SIGILL` `SIGSEGV` | The program ends |

- If the handler sent a quick stop, stderr shows the line
  `[aidin_hand2] quick stop sent before the signal acts`.
- The SDK threads block the termination and suspension signals, so a thread of the application
  receives these signals.

The SDK does not change a signal for which the application installed a handler. In that case the
handler must end the loop and send the hand down the destruction path. The SDK examples only record
the shutdown request as follows, and the destructor of `HandManager` confirms the quick stop after
the loop ends.

```cpp
std::atomic<bool> g_shutdown{false};

int main()
{
  for (const int signal_number : {SIGINT, SIGTERM, SIGHUP, SIGTSTP}) {
    std::signal(signal_number, [](int) { g_shutdown.store(true); });
  }
  ah2::HandManager manager;
  // ... while (!g_shutdown.load()) { ... }
}
```

> [!WARNING]
> In the following cases the SDK cannot send a quick stop, and the actuators may hold the last
> command. To stop the robot hand then, you must cut the power of the robot hand.
>
> - The program receives `SIGKILL` or `SIGSTOP`, or ends with `_exit()`
> - A debugger pauses the program
> - A crash occurs inside the thread of the control loop
> - The PC loses power, or the CAN cable or adapter is disconnected

> [!TIP]
> The following examples run what this chapter describes. The last three entries each mirror one
> structure of 9.3.
>
> - [`17_fault_recovery.cpp`](../../cpp/examples/17_fault_recovery.cpp): catches the exception,
>   groups what to check by the hundreds digit of the code, then recovers from `Faulted` with
>   `clear_fault()` and sends the command again. It caps the number of recovery attempts.
> - [`18_self_managed.cpp`](../../cpp/examples/18_self_managed.cpp): the structure of 9.3.1. It
>   reads the lifecycle every cycle and fills in the missing step, so the first cycle performs the
>   initial connect.
> - [`19_external_server.cpp`](../../cpp/examples/19_external_server.cpp) ·
>   [`19_external_client.cpp`](../../cpp/examples/19_external_client.cpp): the structure of 9.3.2.
>   The server owns the robot hand and the client only sends requests. Start the server first.
> - [`20_exit_on_failure.cpp`](../../cpp/examples/20_exit_on_failure.cpp): the structure of 9.3.3.
>   It exits on the first failure, and it declares
>   [`HandManager`](07_cpp_api_reference/hand_manager.md#handmanager) outside the `try` so the
>   destructor runs on the failure path too.
