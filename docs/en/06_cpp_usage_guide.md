[← AIDIN Hand Gen2 SDK](../../README.md) | English | [한국어](../ko/06_cpp_usage_guide.md)

# C++ usage guide

This document explains how you connect the SDK to an application and control the robot hand.
Complete [5. Build and installation](05_sdk_build_and_install.md) first.

Every symbol lives in the `aidin_hand2` namespace, and the code in this document uses `ah2` as an alias. The list of symbols and fields is in
[7. C++ API reference](07_cpp_api_reference.md).

The examples are in [`cpp/examples/`](../../cpp/examples), and the SDK build produces them, so you run the executable of the same name
under `cpp/build/`. The defaults of the 3 arguments are `left`, `can0` and `gen2`.

The following example runs the `04_homing` example with all 3 arguments specified.

```bash
./cpp/build/04_homing left can0 gen2      # [left|right] [interface] [gen2|gen2b]
```

Every example prints its result to the terminal. When you enter `Ctrl-C` or `Ctrl-Z`, the example ends in the order: stop the loop → confirm the stop →
close the connection → exit. The first comment of each example states what it checks and whether the AIDIN Hand Gen2 actually moves, so read it before you run the example.

The [`22_hand_console.cpp`](../../cpp/examples/22_hand_console.cpp) example lets you check the contents of this document on one screen. You call the lifecycle
functions with number keys, pass the commands of the example postures or change the settings with letter keys, and the screen redraws the `HandState` and `Diagnostics` structs, the setting
values and the SDK log every 100 ms. Run it in a terminal of at least 140 columns and 60 rows, and exit with the `Esc` key.

## Contents

&nbsp;&nbsp;[**1. HandManager and Hand**](#1-handmanager-and-hand)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[1.1 Types](#11-types)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[1.2 HandConfig](#12-handconfig)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[1.3 Create and destroy](#13-create-and-destroy)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[1.4 HandDescription](#14-handdescription)<br>
&nbsp;&nbsp;[**2. Lifecycle**](#2-lifecycle)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[2.1 Lifecycle states](#21-lifecycle-states)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[2.2 State transition calls](#22-state-transition-calls)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[2.3 Transition failure](#23-transition-failure)<br>
&nbsp;&nbsp;[**3. Homing**](#3-homing)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[3.1 Basic behavior](#31-basic-behavior)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[3.2 Asynchronous execution](#32-asynchronous-execution)<br>
&nbsp;&nbsp;[**4. Control settings**](#4-control-settings)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[4.1 Max effort](#41-max-effort)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[4.2 Controllers](#42-controllers)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[4.2.1 Joint position controller](#421-joint-position-controller)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[4.2.2 Joint impedance controller](#422-joint-impedance-controller)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[4.3 Workspace clamp setting](#43-workspace-clamp-setting)<br>
&nbsp;&nbsp;[**5. Command**](#5-command)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.1 Command types](#51-command-types)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.1.1 Joint position](#511-joint-position)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.1.2 Joint impedance](#512-joint-impedance)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.1.3 Actuator position](#513-actuator-position)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.1.4 Actuator effort](#514-actuator-effort)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.1.5 Idle](#515-idle)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.2 Validation and clamp](#52-validation-and-clamp)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.2.1 Rejected by state](#521-rejected-by-state)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.2.2 Rejected by value](#522-rejected-by-value)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.2.3 Workspace clamp](#523-workspace-clamp)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.3 Command lifetime](#53-command-lifetime)<br>
&nbsp;&nbsp;[**6. Kinematics**](#6-kinematics)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[6.1 Conversion functions](#61-conversion-functions)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[6.2 Active and passive joints](#62-active-and-passive-joints)<br>
&nbsp;&nbsp;[**7. HandState**](#7-handstate)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[7.1 Actuators and joints](#71-actuators-and-joints)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[7.2 TactileState](#72-tactilestate)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[7.2.1 Values by area](#721-values-by-area)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[7.2.2 Value of one taxel](#722-value-of-one-taxel)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[7.2.3 Bias removal](#723-bias-removal)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[7.3 CommandedState](#73-commandedstate)<br>
&nbsp;&nbsp;[**8. Diagnostics**](#8-diagnostics)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.1 Alert level](#81-alert-level)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.2 Lifecycle](#82-lifecycle)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.3 Homing state](#83-homing-state)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.4 Error code](#84-error-code)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.5 Actuator state](#85-actuator-state)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.5.1 State values](#851-state-values)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.5.2 Actuators that reported an error](#852-actuators-that-reported-an-error)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.6 Communication state](#86-communication-state)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.6.1 State values](#861-state-values)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.6.2 Communication loss](#862-communication-loss)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.7 Control and communication loop state](#87-control-and-communication-loop-state)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.8 Rejected command count](#88-rejected-command-count)<br>
&nbsp;&nbsp;[**9. Error checking and recovery**](#9-error-checking-and-recovery)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.1 Exceptions](#91-exceptions)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.2 Rejections](#92-rejections)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.3 Faulted state](#93-faulted-state)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.4 Log](#94-log)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.5 Recovery](#95-recovery)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.5.1 Next call by lifecycle](#951-next-call-by-lifecycle)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.5.2 Recovery decision](#952-recovery-decision)<br>
&nbsp;&nbsp;[**10. Program exit**](#10-program-exit)

## 1. HandManager and Hand

### 1.1 Types

An application accesses the AIDIN Hand Gen2 through the [`HandManager`](07_cpp_api_reference/hand_manager.md#handmanager-class) class and the
[`Hand`](07_cpp_api_reference/hand.md#hand-class) class. `HandCore` is the SDK-internal object that handles the connection, the state and the
control of the robot hand, and you access a `HandCore` object only through the `Hand` class.

- `HandManager`: a factory that creates and destroys `HandCore` objects. It returns `Hand` objects
- `Hand`: a handle that points at one `HandCore` object. It connects, controls, configures and queries

### 1.2 HandConfig

The [`HandConfig`](07_cpp_api_reference/types_config.md#handconfig-struct) struct configures the behavior of the `Hand` class.
You specify the `interface_name`, `hand_side` and `hand_model` fields as constructor arguments, and the other fields have defaults.

The following example passes the 3 constructor arguments and changes the other fields.

```cpp
// Example values
ah2::HandConfig config{"can0", ah2::HandSide::Left, ah2::HandModel::Gen2};  // the 3 constructor arguments are required
config.auto_home              = false;
config.rt_cpu_affinity        = -1;
config.disabled_actuators     = {};                                   // for example {3, 7}
config.connection_mode        = ah2::ConnectionMode::TactileIncluded;
config.actuator_safety_policy = ah2::SafetyPolicy::Safe;
config.tactile_safety_policy  = ah2::SafetyPolicy::LooseSafe;
```

| Field | Type | Default | Description |
|---|---|---|---|
| `interface_name` | `std::string` | required | The CAN interface name |
| `hand_side` | [`HandSide`](07_cpp_api_reference/types_description.md#handside-enum) | required | The side of the robot hand (left or right) |
| `hand_model` | [`HandModel`](07_cpp_api_reference/types_description.md#handmodel-enum) | required | The robot hand model (`Gen2` or `Gen2B`) |
| `auto_home` | `bool` | `true` | Whether [`run()`](07_cpp_api_reference/hand.md#handrun) homes automatically. Only when the `homing_state` value is not `Succeeded` |
| `rt_cpu_affinity` | `int` | `-1` | The CPU number to pin the thread of the control and communication loop to (`-1`: no pinning) |
| `disabled_actuators` | `std::vector<int>` | `{}` | The [actuator indexes](01_specification.md#23-actuators) that you do not use |
| `connection_mode` | [`ConnectionMode`](07_cpp_api_reference/types_config.md#connectionmode-enum) | `TactileIncluded` | The connection mode of the robot hand |
| `actuator_safety_policy` | [`SafetyPolicy`](07_cpp_api_reference/types_config.md#safetypolicy-enum) | `Safe` | The safety policy that applies to actuator errors |
| `tactile_safety_policy` | [`SafetyPolicy`](07_cpp_api_reference/types_config.md#safetypolicy-enum) | `LooseSafe` | The safety policy that applies to lost tactile data |

The `disabled_actuators` field specifies the actuators that get no power. The SDK drives the robot hand with the actuators other than the ones you specify.
Specify them **per finger** whenever you can.

You choose the value of the `connection_mode` field by the following criteria.

- `TactileIncluded` (default): when you use the tactile sensors
- `TactileExcluded`: when the robot hand has no tactile sensors or you do not use them
- `TactileOnly`: when you use only the tactile sensors, without the actuators. The [`run()`](07_cpp_api_reference/hand.md#handrun) and
  [`home()`](07_cpp_api_reference/hand.md#handhome) functions throw an E104 exception

The `actuator_safety_policy` field sets the safety policy for actuator errors, and the `tactile_safety_policy` field sets the safety policy for lost tactile data. The `actuator_safety_policy` field defaults to `Safe` and the
`tactile_safety_policy` field to `LooseSafe`. You choose the value by the following criteria.

- `Safe`: when you allow an actuator's `UnderVoltageError` that clears within 1 s, and you allow lost tactile data in the `Running` state
- `StrictSafe`: when the lifecycle must change to `Faulted` if an `UnderVoltageError` does not clear within 100 ms like any other actuator error,
  and also when tactile data is lost in the `Running` state
- `LooseSafe`: when the robot hand must keep working even with lost tactile data. For the `actuator_safety_policy` field, when it must keep working
  in development or hardware checks even with actuator errors

> [!WARNING]
> When the `actuator_safety_policy` field is `LooseSafe`, the robot hand does not stop even when actuator errors repeat. Use it
> only for development and hardware checks. The SDK writes a warning log when it connects.

### 1.3 Create and destroy

The [`create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate) function creates a `HandCore` object and returns a `Hand` object
that points at the created `HandCore` object. The [`connect()`](07_cpp_api_reference/hand.md#handconnect) function makes the communication connection.

The following example creates a `HandManager` object and then a `Hand` object.

```cpp
ah2::HandManager manager;
ah2::Hand hand = manager.create(config);
```

- Calling the [`destroy()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy) or
  [`destroy_all()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy_all) function and destroying the `HandManager` object
  destroy the `HandCore` object. In the `Running` state the order is stop confirmation → closing the connection → destruction, and in the `Connected` and `Faulted`
  states it is closing the connection → destruction.
- On a `Hand` object that points at a destroyed `HandCore` object, the `get_*()` functions other than the state transition functions and the `get_description()` function
  throw an E207 exception, and the `set_*()` functions and the `reset_tactile_bias()` function return `false`. The `get_description()` function returns the same value
  as before the destruction.
- For what happens when the program ends without destroying the objects, see [6.10 Program exit](#10-program-exit).
- You can call the functions of the `Hand` class from several threads. The state transition functions do not run at the same time, and a state transition function waits until the one running on another thread
  ends. As an exception, the `stop()` and `disconnect()` functions and the destruction do not wait, and they interrupt a running `connect()`,
  `run()`, `home()` or `clear_fault()` function, which returns without an exception. Check the lifecycle after the return with the
  `get_lifecycle()` function.

One `HandManager` object can own several `HandCore` objects. You create 2 robot hands by calling the `create()` function twice with settings whose `interface_name` and `hand_side` fields differ.

The following example creates the left hand on `can0` and the right hand on `can1`.

```cpp
ah2::HandConfig left_config{"can0", ah2::HandSide::Left, ah2::HandModel::Gen2};
ah2::HandConfig right_config{"can1", ah2::HandSide::Right, ah2::HandModel::Gen2};
ah2::Hand left  = manager.create(left_config);
ah2::Hand right = manager.create(right_config);
```

### 1.4 HandDescription

The arrays of the state, the command, the settings, the diagnostics and the kinematics are all `std::vector`. The length and the order of an array depend on the robot hand model, and the
[`HandDescription`](07_cpp_api_reference/types_description.md#handdescription-struct) struct provides them as fields.

You read the `HandDescription` struct with the [`get_description()`](07_cpp_api_reference/hand.md#handget_description) function of the `Hand` class. You
create a command object (such as `JointPositionCommand`) and a `HandState` object to read the state by passing the `HandDescription` struct to the constructor. The array
lengths of the object equal the count field values of the `HandDescription` struct that you passed.

The following example creates a command object and a `HandState` object from the `HandDescription` struct.

```cpp
const ah2::HandDescription& description = hand.get_description();

ah2::JointPositionCommand command(description);   // target has the length active_joint_count, all 0
ah2::HandState state(description);                // every array has the length of a count field value of description
```

The following table lists only the fields of the `HandDescription` struct that you use to create arrays.

| Field | Type | Use | Value |
|---|---|---|---|
| `actuator_count` | `std::size_t` | The length of an actuator command<br>The length of `ActuatorState`<br>The length of the max effort<br>The length of `actuator_health` | `16` |
| `joint_count` | `std::size_t` | The length of `JointState` (including the passive joints) | `21` |
| `active_joint_count` | `std::size_t` | The length of a joint command<br>The length of `stiffness` | `16` |
| `actuator_names` | `std::vector<std::string>` | The name of each actuator index | 16 names from `thumb_actuator0` |
| `joint_names` | `std::vector<std::string>` | The name of each joint index | 21 names from `thumb_joint0` |
| `active_joints` | `std::vector<std::size_t>` | `active_joints[i]`: the joint index that corresponds to element `i` of a joint command | `0, 1, 2, 3, 5, 6, 7, 9, 10, 11, 13, 14, 15, 17, 18, 19` |
| `tactile_areas` | `std::vector<TactileArea>` | The tactile areas that the robot hand has, and their order | `Thumb`, `Index`, `Middle`, `Ring`, `Baby`, `Palm` |
| `tactile_area_sizes` | `std::vector<std::size_t>` | The number of taxels of each tactile area | `17, 17, 17, 17, 17, 58` |
| `receive_names` | `std::vector<std::string>` | The order of the receive fields of `comms_health` and the names of the data kinds | 12 names |
| `transmit_names` | `std::vector<std::string>` | The order of the transmit fields of `comms_health` and the names of the data kinds | 1 name, `command` |

To read the `HandDescription` struct without a `Hand` object, pass a `HandModel` enum value to the
[`get_description()`](07_cpp_api_reference/types_description.md#get_description-function) function. The call is the following single line.

```cpp
const ah2::HandDescription& description = ah2::get_description(ah2::HandModel::Gen2);
```

> [!TIP]
> You can check the contents of chapter 1 with the following examples.
>
> - [`01_create_and_destroy.cpp`](../../cpp/examples/01_create_and_destroy.cpp): creates and connects a `Hand` object, prints the
>   `lifecycle` field and the cycle count while updating them until you enter `Ctrl-C`, and then destroys the object with the `destroy()` function.
>   The robot hand does not move.
> - [`02_two_hands.cpp`](../../cpp/examples/02_two_hands.cpp): prints, until you enter `Ctrl-C`, that the cycles of 2 robot hands
>   advance independently of each other.

## 2. Lifecycle

### 2.1 Lifecycle states

The lifecycle of the [`Hand`](07_cpp_api_reference/hand.md#hand-class) class is one of the following 4 values defined in the
[`HandLifecycle`](07_cpp_api_reference/types_state.md#handlifecycle-enum) enum. Check the current lifecycle with the
[`get_lifecycle()`](07_cpp_api_reference/hand.md#handget_lifecycle) function.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/lifecycle/lifecycle_dark.svg">
  <img src="../assets/lifecycle/lifecycle.svg" alt="Hand lifecycle state transitions">
</picture>

| Value | Description |
|---|---|
| `Disconnected` | Data communication with the robot hand has not started |
| `Connected` | The SDK only receives data and does not transmit (no torque) |
| `Running` | The SDK confirmed that the actuators are enabled and transmits control commands |
| `Faulted` | The SDK stopped communication and control because of an error ([6.9.3 Faulted state](#93-faulted-state)) |

### 2.2 State transition calls

A state transition function returns after it confirms the transition.

| Function | States you can call it in | State after success | Transition confirmation | Time limit |
|---|---|---|---|---|
| [`connect()`](07_cpp_api_reference/hand.md#handconnect) | `Disconnected` | `Connected` | Data received | 10 s |
| [`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect) | Any state | `Disconnected` | In the `Running` state, the actuator stop | 1 s |
| [`run()`](07_cpp_api_reference/hand.md#handrun) | `Connected` | `Running` | The actuators are enabled<br>When the `auto_home` field is `true` and the `homing_state` field is not `Succeeded`, homing is done | 4 s<br>With homing: [22 s](#31-basic-behavior) |
| [`stop()`](07_cpp_api_reference/hand.md#handstop) | `Running` | `Connected` | The actuator stop | 1 s |
| [`home()`](07_cpp_api_reference/hand.md#handhome) | `Connected`, `Running` | `Running` | The actuators are enabled and homing is done | [22 s](#31-basic-behavior) |
| [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) | `Connected`, `Faulted` | `Connected` | In `Faulted`: reconnect and then clear the actuator errors. In `Connected`: clear the errors only | `Faulted`: 13 s<br>`Connected`: 3 s |

- When you call a function in a state that does not allow it, the function throws an E2xx exception ([13.3 E2xx Call order](13_error_messages.md#3-e2xx-call-order)).
  In the `Faulted` state, it throws with the error code of the cause that changed the lifecycle to `Faulted` ([13.1.3 Calls refused in Faulted](13_error_messages.md#13-calls-refused-in-faulted)).
- When the state is already the state after success, the `connect()`, `disconnect()`, `run()` and `stop()` functions return immediately without a state transition.
- The `home()` function runs homing again from the start even when the state is already the state after success. The `clear_fault()` function clears the actuator errors even in the
  `Connected` state when there are any.

> [!NOTE]
> You can call the setting functions ([`set_max_effort()`](07_cpp_api_reference/hand.md#handset_max_effort),
> [`set_controller_config()`](07_cpp_api_reference/hand.md#handset_controller_config) and
> [`set_workspace_clamp()`](07_cpp_api_reference/hand.md#handset_workspace_clamp)) and the query functions whose names start with `get_`
> in every lifecycle state, including `Faulted`.

### 2.3 Transition failure

A state transition function fails and throws an exception in the following 3 cases.

- The start check finds that the transition cannot start. The function throws an exception at once without changing the state. The `run()` and `home()` functions throw
  E104, E307, E403, E501 or E502, and the `connect()` function throws E111, E3xx or E601. The cause and the fix for each error code are in
  [13. Error messages and fixes](13_error_messages.md).
- The transition was not confirmed within the time limit. The transition confirmation and the time limit of each function are in
  [6.2.2 State transition calls](#22-state-transition-calls).
- The SDK detected an error before it confirmed the transition and changed the lifecycle to `Faulted` ([6.9.3 Faulted state](#93-faulted-state)).
  The function throws an exception at once, even before the time limit ends.

The lifecycle after a failure is the following.

- `connect()` failure: `Disconnected`
- `disconnect()` failure: `Disconnected`
- `run()` time limit exceeded: `Connected`
- `home()` time limit exceeded: `Connected`
- `stop()` failure: `Faulted`
- The lifecycle changed to `Faulted`: `Faulted`
- `clear_fault()` failure: the lifecycle from before the call

When the `run()` and `home()` functions fail, they send a stop command before they return to the `Connected` state, and when the SDK cannot confirm the stop, the lifecycle changes to
`Faulted`.

> [!NOTE]
> The `run()` function succeeds when all the actuators other than those specified in the `disabled_actuators` field and those whose `actuator_error_code` field is not `None`
> are enabled.

> [!TIP]
> You can check the contents of chapter 2 with the following example.
>
> - [`03_lifecycle_walkthrough.cpp`](../../cpp/examples/03_lifecycle_walkthrough.cpp): you select a
>   transition function with a number key and call it. You can call every function in any lifecycle, so you can also see the cases that throw an exception, and the status line keeps
>   updating, so when you unplug the CAN cable you can watch the transition to `Faulted`.

## 3. Homing

Homing is the procedure that sets the reference of the actuator position. Until the
[`homing_state`](07_cpp_api_reference/types_state.md#homingstate-enum) field becomes `Succeeded`, the
[`set_command()`](07_cpp_api_reference/hand.md#handset_command) function rejects control commands and returns `false`.

### 3.1 Basic behavior

You start homing with one of the following 2 functions.

- The [`home()`](07_cpp_api_reference/hand.md#handhome) function: when you call it in the `Connected` state, the lifecycle becomes `Running`
  after homing finishes.
- The [`run()`](07_cpp_api_reference/hand.md#handrun) function: when the `auto_home` field is `true` (the default), the `run()` function
  runs homing.

After the [`connect()`](07_cpp_api_reference/hand.md#handconnect) function and after the
[`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) function in the `Faulted` state, the `homing_state` value is `NotRun`, so you must
home again.

The `home()` function does not return for up to 22 s until homing succeeds or fails (blocking). Homing runs in the following 6 steps.
The step names are the same as the names in the failure message (E504).

| Step | Time |
|---|---|
| `(1/6) Enable` | Up to 4 s |
| `(2/6) Disable` | Up to 4 s |
| `(3/6) ReEnable` | Up to 4 s |
| `(4/6) PushToHardStop` | 4 s |
| `(5/6) SwitchToHomingMode` | 2 s |
| `(6/6) SetHome` | Up to 4 s |

When homing succeeds, the `homing_state` value becomes `Succeeded` and the SDK writes `homing complete` to the log. When it fails, the
`homing_state` value becomes `Failed` and the function throws an exception ([13.6 E5xx Actuator](13_error_messages.md#6-e5xx-actuator)).

> [!WARNING]
> If something blocks a finger from fully extending, the SDK recognizes the blocked point as the hard stop, and the `homing_state` value
> becomes `Succeeded` with a shifted reference. Clear the surroundings before homing and do not touch the robot hand until it finishes.

### 3.2 Asynchronous execution

To keep the application loop running while it waits for homing, run the `home()` function on another thread with the `std::async` function.

- You cannot copy a `Hand` object, so capture it by reference (`[&hand]`).
- An exception that the `home()` function throws is rethrown at `homing.get()`. Call `homing.get()` inside the `try`
  block that calls the state transition functions.
- If you do not call the `get()` function, you cannot handle an exception that the `home()` function throws when homing fails.
- After you call the `get()` function, `homing.valid()` is `false`, so do not call the `get()` function again.
- A `set_command()` function call before homing finishes rejects the command and returns `false`.

The following example runs homing without stopping the application loop.

```cpp
ah2::JointPositionCommand command(hand.get_description());   // the command to follow after homing

try {
  hand.connect();

  auto homing = std::async(std::launch::async, [&hand] { hand.home(); });
  while (running) {
    // Check whether homing has finished, without waiting
    if (homing.valid() && homing.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
      homing.get();  // the get() function rethrows an exception that the home() function threw
    }
    hand.set_command(command);  // returns false until homing finishes
    // The rest of the work keeps running during homing
    // To interrupt homing on a condition, call hand.stop()
  }
} catch (const ah2::Exception& error) {
  std::cerr << error.what() << '\n';
}
```

> [!TIP]
> You can check the contents of chapter 3 with the following example.
>
> - [`04_homing.cpp`](../../cpp/examples/04_homing.cpp): prints the encoder counts before and after homing, and then keeps updating and printing
>   the encoder counts until you enter `Ctrl-C`.

## 4. Control settings

You can set the max effort, the controller settings and the workspace clamp method regardless of the lifecycle, and they stay after the
[`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect) and
[`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) functions.

### 4.1 Max effort

The max effort is the upper limit of the actuator effort. The unit is 0.1% of the rated current (400 mA), the default is `1000` (400 mA), and the SDK limits
a value outside 0~2000 to `0` or `2000` and then applies it.

You set the limit with the [`set_max_effort()`](07_cpp_api_reference/hand.md#handset_max_effort) function. To apply the same value to all the actuators, pass one
`double`. The following example applies `1000` to all the actuators.

```cpp
hand.set_max_effort(1000.0);
```

To apply a different value to each actuator, pass a `std::vector<double>` whose length is `actuator_count`. The actuator
order is in [1.2 Joints and actuators](01_specification.md#2-joints-and-actuators). The following example applies `1000` to the thumb actuators and `800` to
the other actuators.

```cpp
std::vector<double> max_effort = {
    1000, 1000, 1000, 1000,   // thumb   a0 a1 a2 a3
     800,  800,  800,         // index   a1 a2 a3
     800,  800,  800,         // middle
     800,  800,  800,         // ring
     800,  800,  800};        // baby
hand.set_max_effort(max_effort);
```

In the following cases, the `set_max_effort()` function rejects the request and returns `false`.

- The values contain a NaN or Inf
- The length of the vector differs from the `actuator_count` field value

Check the value in use with the [`get_max_effort()`](07_cpp_api_reference/hand.md#handget_max_effort) function.

### 4.2 Controllers

You change the controller settings by passing a [`JointPositionConfig`](07_cpp_api_reference/types_config.md#jointpositionconfig-struct) or a
[`JointImpedanceConfig`](07_cpp_api_reference/types_config.md#jointimpedanceconfig-struct) struct to the
[`set_controller_config()`](07_cpp_api_reference/hand.md#handset_controller_config) function. The SDK applies the changed settings from the next
cycle.

#### 4.2.1 Joint position controller

The joint position controller is the controller that processes the `JointPositionCommand` command, and it controls the joint angles
by position. You set the low-pass filter and the deadband with the `JointPositionConfig` struct.

The following example sets the defaults.

```cpp
ah2::JointPositionConfig position;
position.filter_enabled = true;
position.cutoff_freq    = 10.0;      // Hz
position.deadband       = 0.000873;  // rad
hand.set_controller_config(position);
```

| Field | Type | Default | Description |
|---|---|---|---|
| `filter_enabled` | `bool` | `true` | Whether to use the filter<br>`false`: skips both the low-pass filter and the deadband |
| `cutoff_freq` | `double` | `10.0` | The cutoff frequency of the low-pass filter [Hz]<br>Attenuates the frequency components above the cutoff frequency<br>`0`: skipped |
| `deadband` | `double` | `0.000873` | The minimum change of a command value to apply [rad]<br>Ignores a command value whose difference from the last applied value is smaller than the minimum change<br>`0`: skipped |

When the `cutoff_freq` or `deadband` field value is NaN, Inf or negative, the `set_controller_config()` function rejects the request and
returns `false`.

Check the values in use with the [`get_joint_position_config()`](07_cpp_api_reference/hand.md#handget_joint_position_config) function.

#### 4.2.2 Joint impedance controller

The joint impedance controller is the controller that processes the `JointImpedanceCommand` command, and it controls the joint angles by
current according to the configured stiffness. You set the stiffness and the low-pass filter with the `JointImpedanceConfig` struct.

You create a `JointImpedanceConfig` object by passing the [`HandDescription`](07_cpp_api_reference/types_description.md#handdescription-struct)
struct to the constructor. You list the values of the `stiffness` field in the active joint order, and the active joint order is in
[1.2 Joints and actuators](01_specification.md#2-joints-and-actuators).

The following example sets j2 of every finger to `0.6` and the other active joints to the default `0.8`.

```cpp
ah2::JointImpedanceConfig impedance(hand.get_description());
impedance.stiffness = {
    0.8, 0.8, 0.6, 0.8,   // thumb   j0 j1 j2 j3
    0.8, 0.6, 0.8,        // index   j1 j2 j3
    0.8, 0.6, 0.8,        // middle
    0.8, 0.6, 0.8,        // ring
    0.8, 0.6, 0.8};       // baby
hand.set_controller_config(impedance);
```

| Field | Type | Default | Description |
|---|---|---|---|
| `stiffness` | `std::vector<double>` | All `0.8` | The stiffness of each active joint<br>Range: 0~1 (`1` is the maximum stiffness of the joint)<br>Length: `active_joint_count` |
| `filter_enabled` | `bool` | `true` | Whether to use the filter<br>`false`: skips the low-pass filter |
| `cutoff_freq` | `double` | `10.0` | The cutoff frequency of the low-pass filter [Hz]<br>Attenuates the frequency components above the cutoff frequency<br>`0`: skipped |

In the following cases, the `set_controller_config()` function rejects the request and returns `false`.

- The length of the `stiffness` field differs from the `active_joint_count` field value
- The `stiffness` field has a value that is NaN, Inf or outside 0~1
- The `cutoff_freq` field value is NaN, Inf or negative

Check the values in use with the [`get_joint_impedance_config()`](07_cpp_api_reference/hand.md#handget_joint_impedance_config) function.

### 4.3 Workspace clamp setting

The workspace clamp method is how the [`set_command()`](07_cpp_api_reference/hand.md#handset_command) function projects the `target` field of a
joint command into the workspace of each finger. You set it by passing a
[`WorkspaceClamp`](07_cpp_api_reference/types_config.md#workspaceclamp-enum) value to the
[`set_workspace_clamp()`](07_cpp_api_reference/hand.md#handset_workspace_clamp) function.

- `Nearest` (default): projects to the nearest point on the boundary. The flexion and the abduction can change together
- `PreserveFlexion`: keeps the flexion command and reduces only the abduction

The workspace of each finger and the formula for the projected point of each method are in [12. Joint limits](12_workspace_limits.md).

The following example sets `PreserveFlexion`.

```cpp
hand.set_workspace_clamp(ah2::WorkspaceClamp::PreserveFlexion);
```

The SDK applies the changed method from the next `set_command()` call. It does not project the `target` field of a command that you already passed again.

When you pass a value that the `WorkspaceClamp` enum does not define, the `set_workspace_clamp()` function rejects the request and returns `false`.

Check the method in use with the [`get_workspace_clamp()`](07_cpp_api_reference/hand.md#handget_workspace_clamp) function.

> [!TIP]
> You can check the contents of chapter 4 with the following example. The controller settings are at the start of the examples
> [`09_joint_position.cpp`](../../cpp/examples/09_joint_position.cpp) and
> [`10_joint_impedance.cpp`](../../cpp/examples/10_joint_impedance.cpp).
>
> - [`05_max_effort.cpp`](../../cpp/examples/05_max_effort.cpp): sets the same limit on all the actuators and then switches to the per-actuator limit of
>   [6.4.1 Max effort](#41-max-effort).
>   It passes the example
>   values of [6.5.1.1 Joint position](#511-joint-position) once and holds them until you enter `Ctrl-C`, and it prints the measured current together with the limit. When you hold a finger, the measured
>   current rises up to the limit.

## 5. Command

### 5.1 Command types

You create a command from one of the 5 structs in the following table and pass it to the [`set_command()`](07_cpp_api_reference/hand.md#handset_command)
function, and the robot hand moves according to the command that you passed.

| Command struct | Input | Value sent to the actuators |
|---|---|---|
| [`JointPositionCommand`](07_cpp_api_reference/types_command.md#jointpositioncommand-struct) | joint position [rad] | actuator position |
| [`JointImpedanceCommand`](07_cpp_api_reference/types_command.md#jointimpedancecommand-struct) | joint position [rad] | actuator effort |
| [`ActuatorPositionCommand`](07_cpp_api_reference/types_command.md#actuatorpositioncommand-struct) | actuator position [encoder count] | actuator position |
| [`ActuatorEffortCommand`](07_cpp_api_reference/types_command.md#actuatoreffortcommand-struct) | actuator effort [0.1% of rated current] | actuator effort |
| [`Idle`](07_cpp_api_reference/types_command.md#idle-struct) | none | actuator effort `0` |

You create the 4 commands other than `Idle` by passing the
[`HandDescription`](07_cpp_api_reference/types_description.md#handdescription-struct) struct to the constructor.
The constructor sets the length of the `target` field to the field value of the `HandDescription` struct in the following table.

| Command struct | Length of the `target` field | Order of the `target` field |
|---|---|---|
| `JointPositionCommand`<br>`JointImpedanceCommand` | `active_joint_count` | [1.2.2 Active joints](01_specification.md#22-active-joints) |
| `ActuatorPositionCommand`<br>`ActuatorEffortCommand` | `actuator_count` | [1.2.3 Actuators](01_specification.md#23-actuators) |

A joint and an actuator at the same index do not correspond to each other. The conversion is in [6.6 Kinematics](#6-kinematics).

> [!NOTE]
> The effort of every command is limited to the [max effort](#41-max-effort) or less.

#### 5.1.1 Joint position

The `JointPositionCommand` command takes a joint angle for each active joint. The unit of the `target` field is rad, and
the joint position controller processes it. The controller settings are in [6.4.2.1 Joint position controller](#421-joint-position-controller).
The following example sets the joint angles.

```cpp
ah2::JointPositionCommand joint_position(hand.get_description());
joint_position.target = {
    1.5708, 0.0,    0.0,    1.2217,  // thumb   j0 j1 j2 j3
   -0.2618, 0.0,    0.0,             // index   j1 j2 j3
    0.2618, 0.0,    0.0,             // middle
    0.0,    1.5708, 1.3963,          // ring
    0.0,    1.5708, 1.3963};         // baby
hand.set_command(joint_position);
```

The j1 of the index and of the middle finger in the example values are outside the workspace, so the SDK projects them into the workspace before it sends them.

#### 5.1.2 Joint impedance

The `JointImpedanceCommand` command takes a joint angle for each active joint. The unit of the `target` field is rad, and
the joint impedance controller processes it. The controller settings are in [6.4.2.2 Joint impedance controller](#422-joint-impedance-controller).
The following example sets the joint angles.

```cpp
ah2::JointImpedanceCommand joint_impedance(hand.get_description());
joint_impedance.target = {
    1.5708, 0.0,    0.0,    1.2217,  // thumb   j0 j1 j2 j3
   -0.2618, 0.0,    0.0,             // index   j1 j2 j3
    0.2618, 0.0,    0.0,             // middle
    0.0,    1.5708, 1.3963,          // ring
    0.0,    1.5708, 1.3963};         // baby
hand.set_command(joint_impedance);
```

#### 5.1.3 Actuator position

The `ActuatorPositionCommand` command takes a position for each actuator. The unit of the `target` field is the encoder count, and the SDK sends it to the actuators
without going through a controller. The SDK sends a value smaller than `1000` as `1000`. The following example sets a position for each
actuator.

```cpp
ah2::ActuatorPositionCommand actuator_position(hand.get_description());
actuator_position.target = {
    257540, 1000,   1000,  167620,  // thumb   a0 a1 a2 a3
    1000,   21524,  1000,           // index   a1 a2 a3
    21524,  1000,   1000,           // middle
    219255, 219255, 146365,         // ring
    219255, 219255, 146365};        // baby
hand.set_command(actuator_position);
```

#### 5.1.4 Actuator effort

The `ActuatorEffortCommand` command takes an effort for each actuator. The unit of the `target` field is 0.1% of the rated current, and
the SDK sends it to the actuators without going through a controller. The following example sets effort `300` on all the actuators.

```cpp
ah2::ActuatorEffortCommand actuator_effort(hand.get_description());
actuator_effort.target = {
    300, 300, 300, 300,   // thumb   a0 a1 a2 a3
    300, 300, 300,        // index   a1 a2 a3
    300, 300, 300,        // middle
    300, 300, 300,        // ring
    300, 300, 300};       // baby
hand.set_command(actuator_effort);
```

#### 5.1.5 Idle

The `Idle` command keeps the `Running` state and sends effort `0` to every actuator. The call is the following single line.

```cpp
hand.set_command(ah2::Idle{});
```

### 5.2 Validation and clamp

The `set_command()` function runs the length check → the state check (lifecycle, homing) → the value check (NaN, Inf) →
the workspace projection (joint commands) in order and returns `true`. From the next cycle, the command that you passed
controls the robot hand.

When a command fails a check, the `set_command()` function rejects it and returns `false`. The SDK does not send the rejected command and
**keeps sending the last command.** The SDK writes the reason for the rejection to the log ([6.9.2 Rejections](#92-rejections)).

The following example checks for a rejection with the return value of the `set_command()` function.

```cpp
ah2::JointPositionCommand joint_position(hand.get_description());
joint_position.target = {
    1.5708, 0.0,    0.0,    1.2217,  // thumb   j0 j1 j2 j3
   -0.2618, 0.0,    0.0,             // index   j1 j2 j3
    0.2618, 0.0,    0.0,             // middle
    0.0,    1.5708, 1.3963,          // ring
    0.0,    1.5708, 1.3963};         // baby
if (!hand.set_command(joint_position)) {
  // The SDK keeps sending the last command. The reason for the rejection is in the SDK log
}
```

#### 5.2.1 Rejected by state

The `set_command()` function accepts a command when the `lifecycle` field is `Running` and the
[`homing_state`](07_cpp_api_reference/types_state.md#homingstate-enum) field is `Succeeded`.
When the conditions are not met, it rejects the command.

| State | Error code |
|---|---|
| `lifecycle` is `Disconnected` | E202 |
| `lifecycle` is `Connected`, including before the [`run()`](07_cpp_api_reference/hand.md#handrun) function confirms the enable | E204 |
| `lifecycle` is `Running` and `homing_state` is not `Succeeded` | E205 |
| `lifecycle` is `Faulted` | The error code of the cause that changed the lifecycle to `Faulted` ([6.9.3 Faulted state](#93-faulted-state)) |

The cause and the fix for each error code are in [13.3 E2xx Call order](13_error_messages.md#3-e2xx-call-order).

#### 5.2.2 Rejected by value

When the `target` field has a NaN or Inf, or the `target` field of the `ActuatorPositionCommand` struct has a value outside the `int32` range,
the `set_command()` function rejects the command. The `rejected_command_count` field of the
[`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics-struct) struct increases by 1 and the SDK writes a warning log.

#### 5.2.3 Workspace clamp

For a joint command that passed the value check, the SDK projects the `target` field into the workspace of each finger. The projection method is the one you set in
[6.4.3 Workspace clamp setting](#43-workspace-clamp-setting).

The range model is in [12. Joint limits](12_workspace_limits.md). To check the projection result before you pass the command, call the
[`clamp()`](07_cpp_api_reference/types_command.md#jointpositioncommandclamp) function as in
`command.clamp(hand.get_description(), hand.get_workspace_clamp())`.

> [!WARNING]
> The SDK does not consider self-collision. For a command inside the workspace, it sends the command as it is, even a posture in which the fingers touch each other.

### 5.3 Command lifetime

Before you pass a command, after you pass a command, and after the robot hand leaves the `Running` state, the robot hand behaves as follows.

| When | Behavior of the robot hand |
|---|---|
| After the `run()` function | Holds the position of the moment it was enabled |
| After homing | Holds the home posture |
| After the `set_command()` function returns `true` | The command that you passed<br>Held until the next `set_command()` call returns `true` |
| After leaving the `Running` state | The last command is deleted<br>When the lifecycle returns to `Running`, the robot hand holds the position of the moment it was enabled |

Pass a command again after the lifecycle returns to `Running`.

> [!TIP]
> You can check the contents of chapter 5 with the following examples. Each example passes the example values of [6.5.1 Command types](#51-command-types) once and
> holds them until you enter `Ctrl-C`.
>
> - [`09_joint_position.cpp`](../../cpp/examples/09_joint_position.cpp): sets the controller with the example values of
>   [6.4.2.1 Joint position controller](#421-joint-position-controller), and prints the target and the measured angle of the joints.
> - [`10_joint_impedance.cpp`](../../cpp/examples/10_joint_impedance.cpp): sets the controller with the example values of
>   [6.4.2.2 Joint impedance controller](#422-joint-impedance-controller), and prints the target and the measured angle of the joints and the measured
>   current of the actuators.
> - [`11_actuator_position.cpp`](../../cpp/examples/11_actuator_position.cpp): prints that the target is sent without going through
>   a controller.
> - [`12_actuator_effort.cpp`](../../cpp/examples/12_actuator_effort.cpp): the fingers bend until they are blocked, and it prints the setpoint of the actuators
>   and the measured current.

## 6. Kinematics

The kinematics functions convert between joint space and actuator space, and you call them without a [`Hand`](07_cpp_api_reference/hand.md#hand-class)
object. You use them to check a target before you pass a command, or to convert a recorded encoder value to joint angles later.

### 6.1 Conversion functions

Pass a [`HandModel`](07_cpp_api_reference/types_description.md#handmodel-enum) enum value as the first argument of a conversion function.
The lengths of the input and the output are the field values of the
[`HandDescription`](07_cpp_api_reference/types_description.md#handdescription-struct) struct of the robot hand model that you passed as the first argument.

| Function | Input | Input length | Output | Output length |
|---|---|---|---|---|
| [`fk_actuator_to_joint()`](07_cpp_api_reference/hand_kinematics.md#fk_actuator_to_joint-function) | encoder count | `actuator_count` | rad | `joint_count` |
| [`ik_joint_to_actuator()`](07_cpp_api_reference/hand_kinematics.md#ik_joint_to_actuator-function) | rad | `active_joint_count` | encoder count | `actuator_count` |

A conversion function writes the result into the `std::vector` variable that is the last argument. To avoid new memory allocation, create the
`std::vector` variable of the output argument outside the loop and pass the same variable each time you call inside the loop.

The following example converts active joint angles to actuator positions and then converts them back to joint angles.

```cpp
const ah2::HandModel hand_model = ah2::HandModel::Gen2;

// Active joint angles [rad], length active_joint_count
const std::vector<double> active_joint = {
    1.5708, 0.0,    0.0,    1.2217,  // thumb   j0 j1 j2 j3
   -0.2618, 0.0,    0.0,             // index   j1 j2 j3
    0.2618, 0.0,    0.0,             // middle
    0.0,    1.5708, 1.3963,          // ring
    0.0,    1.5708, 1.3963};         // baby

std::vector<int>    encoder;   // the ik result
std::vector<double> joints;    // the fk result

ah2::ik_joint_to_actuator(hand_model, active_joint, encoder);   // encoder has the length actuator_count
ah2::fk_actuator_to_joint(hand_model, encoder, joints);         // joints has the length joint_count
```

When you pass the `actuators.position_count` field value of the [`HandState`](07_cpp_api_reference/types_state.md#handstate-struct) struct to the
`fk_actuator_to_joint()` function, you get the same result as the `joints.position_rad` field of the same cycle.

### 6.2 Active and passive joints

An active joint is a joint whose angle you put in the `target` field of a joint command. A passive joint is not part of a joint command, and you can only read its angle from the
[`JointState`](07_cpp_api_reference/types_state.md#jointstate-struct) struct.
The `active_joints` field of the `HandDescription` struct is the list of the joint index of each active joint. The following example reads the values of the active joints
from the result of the forward kinematics and builds a command.

```cpp
const ah2::HandModel hand_model = ah2::HandModel::Gen2;
const ah2::HandDescription& description = ah2::get_description(hand_model);
const std::vector<int> encoder(description.actuator_count, 1000);   // the recorded encoder counts

std::vector<double> joints;
ah2::fk_actuator_to_joint(hand_model, encoder, joints);

ah2::JointPositionCommand command(description);
for (std::size_t j = 0; j < description.active_joint_count; ++j) {
  command.target[j] = joints[description.active_joints[j]];
}
```

> [!WARNING]
> When you assign the result of the forward kinematics to the `target` field of a command, read the values with the joint indexes of the `active_joints` field.
> If you copy as many values as the `active_joint_count` field value from the start, the values are assigned to different joints from the finger after the thumb, and the robot hand moves
> into a posture that you did not intend.

> [!TIP]
> You can check the contents of chapter 6 with the following example.
>
> - [`13_kinematics.cpp`](../../cpp/examples/13_kinematics.cpp): converts a target to actuator positions and then back to
>   joint angles, and prints the length of each array and the round-trip error. The conversion part runs even without a robot hand. When a robot hand
>   is connected, it prints, until you enter `Ctrl-C`, that the `joints.position_rad` field equals the forward kinematics result of the encoder counts.

## 7. HandState

The [`HandState`](07_cpp_api_reference/types_state.md#handstate-struct) struct contains the state of the actuators, the joints, the tactile sensors and the command, and you read its values with the
[`get_state()`](07_cpp_api_reference/hand.md#handget_state) function.

To avoid new memory allocation, create the `HandState` object outside the loop and pass it to the `get_state()` function in every cycle inside the loop.
The following example creates a `HandState` object and reads it every cycle.

```cpp
ah2::HandState state(hand.get_description());   // created outside the loop

while (running) {
  hand.get_state(state);
  // Read the fields of state
}
```

| Field | Type | Description |
|---|---|---|
| `timestamp` | `std::int64_t` | The time of the cycle that the `get_state()` function read [ns, `CLOCK_REALTIME`] |
| `actuators` | [`ActuatorState`](07_cpp_api_reference/types_state.md#actuatorstate-struct) | The position, velocity and current of each actuator |
| `joints` | [`JointState`](07_cpp_api_reference/types_state.md#jointstate-struct) | The angle, velocity and estimated torque of each joint |
| `tactile` | [`TactileState`](07_cpp_api_reference/types_state.md#tactilestate-class) | The tactile sensor values |
| `commanded` | [`CommandedState`](07_cpp_api_reference/types_state.md#commandedstate-struct) | The command of this cycle and the values sent to the actuators |

The `get_state()` function and the [`get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics) function each read the latest value at the moment of the call.
Even when you call the `get_state()` and `get_diagnostics()` functions one after the other, if the next cycle starts between the two calls, you read values of different cycles.

### 7.1 Actuators and joints

The `actuators` field (the `ActuatorState` struct) holds the measured values of each actuator, and the `joints` field (the `JointState` struct) holds the values that the SDK
converted from the actuator values to joint space with the kinematics. The array order and the figure of the joint positions are in
[1.2 Joints and actuators](01_specification.md#2-joints-and-actuators).

| Field | Type | Unit | Length |
|---|---|---|---|
| `actuators.position_count` | `std::vector<std::int32_t>` | encoder count | `actuator_count` |
| `actuators.velocity_rpm` | `std::vector<std::int32_t>` | rpm | `actuator_count` |
| `actuators.current_mA` | `std::vector<std::int16_t>` | mA | `actuator_count` |
| `joints.position_rad` | `std::vector<double>` | rad | `joint_count` |
| `joints.velocity_rad_s` | `std::vector<double>` | rad/s | `joint_count` |
| `joints.effort_Nm` | `std::vector<double>` | N·m | `joint_count` |

The following example prints every field of the actuators and the joints with its name, one line at a time.

```cpp
const ah2::HandDescription& description = hand.get_description();
ah2::HandState state(description);

hand.get_state(state);

std::printf("%-16s %14s %12s %10s\n", "actuator", "position_count", "velocity_rpm", "current_mA");
for (std::size_t i = 0; i < description.actuator_count; ++i) {
  std::printf("%-16s %14d %12d %10d\n", description.actuator_names[i].c_str(),
              state.actuators.position_count[i], state.actuators.velocity_rpm[i],
              state.actuators.current_mA[i]);
}
std::printf("%-16s %12s %14s %9s\n", "joint", "position_rad", "velocity_rad_s", "effort_Nm");
for (std::size_t j = 0; j < description.joint_count; ++j) {
  std::printf("%-16s %12.3f %14.3f %9.3f\n", description.joint_names[j].c_str(),
              state.joints.position_rad[j], state.joints.velocity_rad_s[j], state.joints.effort_Nm[j]);
}
```

For the actuators and for the joints, the program first prints a column name line, and under each column name line it prints `actuator_count` lines of actuators and `joint_count` lines of
joints. The column names are the field names, with the unit at the end of the name. The following output is a part, and the values are examples.

```text
actuator         position_count velocity_rpm current_mA
thumb_actuator0           10240            0         42
thumb_actuator1           -3584            0        -18
...
joint            position_rad velocity_rad_s effort_Nm
thumb_joint0            0.200          0.000     0.012
...
thumb_joint4            0.410          0.000       nan
...
```

> [!IMPORTANT]
> The `joints.effort_Nm` field is a value that the SDK calculates from the actuator current. It does not reflect the loss and the friction of the actuators, so it can differ from the actual joint
> torque. For `joint4`, the passive joint, it is NaN.

### 7.2 TactileState

The `state.tactile` field (the `TactileState` class) holds, for each taxel of the fingers and the palm, the raw value that the SDK received from the sensor (`std::int32_t`, no unit). The harder
you press a taxel, the greater the value.

#### 7.2.1 Values by area

You read the tactile values by tactile area. You specify a tactile area with a
[`TactileArea`](07_cpp_api_reference/types_description.md#tactilearea-enum) value
(`Thumb`, `Index`, `Middle`, `Ring`, `Baby` and `Palm`), and you check the tactile areas that each robot hand model provides with the `tactile_areas` field of the
[`HandDescription`](07_cpp_api_reference/types_description.md#handdescription-struct) struct. The following example prints every tactile area of the
`tactile_areas` field with the area name.

```cpp
const ah2::HandDescription& description = hand.get_description();
ah2::HandState state(description);
hand.get_state(state);

// First line: the indexes up to the area with the most taxels
std::size_t max_taxels = 0;
for (ah2::TactileArea area : description.tactile_areas) {
  max_taxels = std::max(max_taxels, state.tactile[area].size());
}
std::printf("%-6s", "area");
for (std::size_t i = 0; i < max_taxels; ++i) {
  std::printf(" %6zu", i);
}
std::printf("\n");

for (ah2::TactileArea area : description.tactile_areas) {
  std::printf("%-6s", ah2::to_string(area));
  for (std::int32_t value : state.tactile[area]) {
    std::printf(" %6d", value);
  }
  std::printf("\n");
}
```

The first line prints the taxel indexes, and under the first line each tactile area prints on one line. Each line prints the taxel values of the area in index
order. The following output is a part, and the values are examples.

```text
area        0      1      2      3      4      5 ...
Thumb     512    498    530    521    507    515 ...
Index     488    502   1840   2213    495    510 ...
...
Palm      530    519    524    508    511    527 ...
```

#### 7.2.2 Value of one taxel

You read one taxel by the tactile area and the index inside the area. The following example reads taxel 7 of the index finger area.

```cpp
const std::int32_t value = state.tactile[ah2::TactileArea::Index][7];   // taxel 7 of the index finger area
```

The taxel number written in the figure of [1.3 Tactile sensors](01_specification.md#3-tactile-sensors) is the index inside the area.

#### 7.2.3 Bias removal

To remove the bias from the tactile raw values, call the [`set_tactile_bias()`](07_cpp_api_reference/hand.md#handset_tactile_bias) function while nothing
touches the robot hand. The following example sets the bias and then reads the values with the bias subtracted and the bias that was set.

```cpp
// Call it while nothing touches the robot hand
hand.set_tactile_bias();

// It applies from the next cycle, so wait 10 ms and then read
std::this_thread::sleep_for(std::chrono::milliseconds(10));
ah2::HandState state(hand.get_description());
hand.get_state(state);                                    // the tactile field is the raw value minus the bias
const ah2::TactileState bias = hand.get_tactile_bias();   // the tactile bias that was set
```

- From the next cycle, the `state.tactile` field holds, for each taxel, the raw value minus the bias, and it can be negative.
- The bias stays until you call the [`reset_tactile_bias()`](07_cpp_api_reference/hand.md#handreset_tactile_bias) function, and
  it also remains after `disconnect()` and `clear_fault()`.
- The `set_tactile_bias()` and `reset_tactile_bias()` functions accept the request and return `true` in the `Connected` and `Running` states. In any other state they reject the request and return `false`.

### 7.3 CommandedState

The `commanded` field (the `CommandedState` struct) contains the command that controls the robot hand in this cycle and the values sent to the actuators.

| Field | Type | Description |
|---|---|---|
| `commanded.command_mode` | [`CommandMode`](07_cpp_api_reference/types_command.md#commandmode-enum) | The kind of command struct<br>`Idle`, `JointPosition`, `JointImpedance`, `ActuatorPosition` or `ActuatorEffort` |
| `commanded.target` | `std::vector<double>` | The value of the `target` field of the command<br>Joint command: length `active_joint_count`, in active joint order<br>Actuator command: length `actuator_count`, in actuator order<br>`Idle`: length 0 |
| `commanded.setpoint_mode` | [`SetpointMode`](07_cpp_api_reference/types_state.md#setpointmode-enum) | The kind of value in the `setpoint` field<br>`None`: no value sent<br>`ActuatorPosition`: actuator position [encoder count]<br>`ActuatorEffort`: actuator effort [0.1% of rated current] |
| `commanded.setpoint` | `std::vector<double>` | The target value that the SDK calculated from the command and sent to the actuators<br>Length: `actuator_count`<br>Order: actuator order |
| `commanded.source` | [`CommandSource`](07_cpp_api_reference/types_state.md#commandsource-enum) | What controls the robot hand in this cycle<br>`None`: no value sent (the `Connected` state, and the `Faulted` state in which no stop is sent)<br>`Command`: the command passed to the `set_command()` function<br>`Internal`: the SDK itself |

When the `source` field value is not `Command`, the `target` and `setpoint` fields are NaN.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/command/command_flow_dark.svg">
  <img src="../assets/command/command_flow.svg" alt="The controller that each kind of command goes through and the value sent to the actuators">
</picture>

> [!TIP]
> You can check the contents of chapter 7 with the following examples.
>
> - [`14_read_state.cpp`](../../cpp/examples/14_read_state.cpp): prints the `setpoint_mode` field before the `run()` function is called, then passes the example values of
>   [6.5.1.1 Joint position](#511-joint-position) once, and until you enter `Ctrl-C` keeps updating and printing the target that you passed, the applied target and the measured
>   values.
> - [`15_tactile.cpp`](../../cpp/examples/15_tactile.cpp): sets the bias with the `set_tactile_bias()` function while nothing is touching,
>   and then keeps updating and printing the difference from the bias for each finger and palm area. It applies no torque.

## 8. Diagnostics

The [`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics-struct) struct gathers the state of the robot hand and the control and communication loop in one struct, and you
read its values with the [`get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics) function.

To avoid new memory allocation, create the `Diagnostics` object outside the loop and pass it to the `get_diagnostics()` function inside the loop.
The following example creates a `Diagnostics` object and checks the `alert` field in the loop.

```cpp
ah2::Diagnostics diagnostics(hand.get_description());   // created outside the loop

while (running) {
  hand.get_diagnostics(diagnostics);
  if (diagnostics.alert != ah2::Alert::None) {
    std::cerr << ah2::to_string(diagnostics.alert) << ", error_code " << diagnostics.error_code << '\n';
  }
}
```

The fields of the `Diagnostics` struct are the following. In the `Running` state, when the control and communication loop works normally, each field has the value in the normal value
column.

| Field | Type | Description | Normal value |
|---|---|---|---|
| `alert` | [`Alert`](07_cpp_api_reference/types_diagnostics.md#alert-enum) | The alert level | `None` |
| `lifecycle` | [`HandLifecycle`](07_cpp_api_reference/types_state.md#handlifecycle-enum) | The current lifecycle | `Running` |
| `homing_state` | [`HomingState`](07_cpp_api_reference/types_state.md#homingstate-enum) | The homing progress | `Succeeded` |
| `error_code` | `std::uint16_t` | The error code of the cause that changed the lifecycle to `Faulted` | `0` |
| `actuator_health` | [`std::vector<ActuatorHealth>`](07_cpp_api_reference/types_diagnostics.md#actuatorhealth-struct) | The status of each actuator | `actuator_error_code` and `issue` of every actuator are `None` |
| `comms_health` | [`CommsHealth`](07_cpp_api_reference/types_diagnostics.md#commshealth-struct) | The receive and transmit status and the period of each data kind | Every value of `receive_status` and `transmit_status` is `Ok` |
| `loop_health` | [`LoopHealth`](07_cpp_api_reference/types_diagnostics.md#loophealth-struct) | The period and the processing time of the control and communication loop | `period_ms` near 2 ms |
| `rejected_command_count` | `std::uint64_t` | The cumulative number of commands rejected in the value check | A value that does not increase |

### 8.1 Alert level

The `alert` field is the alert level of a problem that the SDK detected in the other fields. When the `alert` field value is not `None`, look for the cause in the
fields that meet a condition in the following table. In the `Disconnected` state, it is always `None`.

| Value | Condition |
|---|---|
| `Error` | `lifecycle`: `Faulted`<br>`transmit_status`: `Failed`<br>`receive_status` of the actuator data: `Lost` or `Inactive`<br>An actuator whose `issue` is not `None`<br>An actuator whose `enabled` is `false` in the `Running` state |
| `Warn` | An actuator whose `actuator_error_code` is not `None`<br>`receive_status` of the tactile data: `Lost` or `Inactive`<br>`period_ms`: 3 ms or more |
| `None` | None of the `Error` and `Warn` conditions applies |

### 8.2 Lifecycle

The `lifecycle` field is the current lifecycle, the same as the value that the [`get_lifecycle()`](07_cpp_api_reference/hand.md#handget_lifecycle)
function returns. The meaning of each state and the transitions are in [6.2 Lifecycle](#2-lifecycle). In the `Faulted` state, check the cause with the `error_code`
field.

### 8.3 Homing state

The `homing_state` field is the homing progress. The homing procedure is in [6.3 Homing](#3-homing).

| Value | Meaning |
|---|---|
| `NotRun` | Homing has not run. Right after the `connect()` function call, and after you call the `clear_fault()` function in the `Faulted` state |
| `InProgress` | Homing is in progress |
| `Succeeded` | Homing is done<br>When `lifecycle` is `Running`, the value in which the `set_command()` function accepts a command |
| `Failed` | Homing failed |

### 8.4 Error code

The `error_code` field is the error code of the cause that changed the lifecycle of the robot hand to `Faulted`, and it is `0` when the lifecycle is not `Faulted`. The cause and the fix for each
error code are in [13. Error messages and fixes](13_error_messages.md). When you pass the `error_code` field value to the
[`can_reconnect()`](07_cpp_api_reference/types_error.md#can_reconnect-function) function, it decides whether the failure can be recovered by retrying
([6.9.1 Exceptions](#91-exceptions)).

### 8.5 Actuator state

The `actuator_health` field is a vector of the `ActuatorHealth` struct, its elements are in actuator order, and its length is the `actuator_count` field value.

#### 8.5.1 State values

| Field | Type | Description | Normal value |
|---|---|---|---|
| `enabled` | `bool` | Whether the actuator is enabled | `Running` state: `true`<br>Other states: `false` |
| `actuator_error_code` | [`ActuatorErrorCode`](07_cpp_api_reference/types_diagnostics.md#actuatorerrorcode-enum) | The error that the actuator currently reports | `None` |
| `issue` | [`ActuatorIssue`](07_cpp_api_reference/types_diagnostics.md#actuatorissue-enum) | A problem that the SDK detected and recorded for the actuator | `None` |

The following example prints the actuators that have a problem.

```cpp
const ah2::HandDescription& description = hand.get_description();
ah2::Diagnostics diagnostics(description);
hand.get_diagnostics(diagnostics);

std::printf("%-16s %-21s %s\n", "actuator", "issue", "actuator_error_code");
for (std::size_t i = 0; i < description.actuator_count; ++i) {
  const ah2::ActuatorHealth& actuator = diagnostics.actuator_health[i];
  if (actuator.issue != ah2::ActuatorIssue::None ||
      actuator.actuator_error_code != ah2::ActuatorErrorCode::None) {
    std::printf("%-16s %-21s %s\n", description.actuator_names[i].c_str(),
                ah2::to_string(actuator.issue), ah2::to_string(actuator.actuator_error_code));
  }
}
```

The first line prints the column names, and under it the program prints one line for each actuator whose `issue` field or `actuator_error_code` field value is not
`None`. The following example shows the output when 2 actuators have a problem.

```text
actuator         issue                 actuator_error_code
thumb_actuator2  None                  OverCurrentError
middle_actuator3 NoResponse            None
```

#### 8.5.2 Actuators that reported an error

The SDK behaves as follows for an actuator that reported an error.

- An actuator whose `actuator_error_code` field value is not `None`, or whose `enabled` field value is `false`, does not follow commands until the SDK enables it again. The
  other actuators keep following the commands.
- When the actuator is not enabled again, the lifecycle of the robot hand changes to `Faulted`. The condition for the change depends on the `actuator_safety_policy`
  field value, and it is described in the [`SafetyPolicy`](07_cpp_api_reference/types_config.md#safetypolicy-enum) enum.

The cause for each `actuator_error_code` value is in [13.9.1 Actuator error codes](13_error_messages.md#91-actuator-error-codes), and the conditions that record each `issue` value
are in [13.9.2 Actuator issues](13_error_messages.md#92-actuator-issues).

### 8.6 Communication state

The `comms_health` field (the `CommsHealth` struct) contains the receive and transmit status and the period of each data kind. Each array has the same order as the `receive_names` and
`transmit_names` fields of the [`HandDescription`](07_cpp_api_reference/types_description.md#handdescription-struct) struct.

#### 8.6.1 State values

| Field | Type | Description | Normal value |
|---|---|---|---|
| `receive_status` | `std::vector<CommsStatus>` | The receive status of each data kind | `Ok` |
| `receive_interval_ms` | `std::vector<float>` | The receive period of each data kind (ms) | Actuator data: near 2 ms<br>Tactile data: near 10 ms |
| `transmit_status` | `std::vector<CommsStatus>` | The transmit status of the command | `Ok` |
| `transmit_interval_ms` | `std::vector<float>` | The transmit period of the command (ms) | Near 2 ms |

A period value is a number only when the status is `Ok`, and it is NaN in any other status. The status values are the values of the
[`CommsStatus`](07_cpp_api_reference/types_diagnostics.md#commsstatus-enum) enum.

| Value | Receive | Transmit |
|---|---|---|
| `Inactive` | Nothing has been received yet in this connection | The SDK does not transmit a command |
| `Ok` | Received within 100 ms | Transmitted within 100 ms |
| `Lost` | Nothing received for more than 100 ms after receiving started | - |
| `Failed` | - | The transmit failed and the lifecycle changed to `Faulted` |

#### 8.6.2 Communication loss

The SDK monitors the actuator data receive, the tactile data receive and the command transmit separately. When communication is lost, the SDK behaves as follows.

| Lost communication | Criterion | SDK behavior | `error_code` |
|---|---|---|---|
| Actuator data receive | `position`, `velocity`, `current`: nothing received for 100 ms<br>`status`: nothing received for 500 ms | Changes the lifecycle to `Faulted` and stops transmitting | E403 |
| Command transmit | The transmit fails | Changes the lifecycle to `Faulted` and stops transmitting | E404 |
| Tactile data receive | Nothing received for 100 ms | Depends on the `tactile_safety_policy` field value<br>`LooseSafe`: writes a warning log<br>`Safe`: writes a warning log, and the `run()` and `home()` function calls fail<br>`StrictSafe`: in the `Connected` state, writes a warning log, and the `run()` and `home()` function calls fail<br>`StrictSafe`: in the `Running` state, sends a stop and changes the lifecycle to `Faulted` | E403 |

When tactile data is lost and then received again, the SDK writes an info log. When the loss and the recovery repeat within 1 s, the SDK writes only the first loss and the first
recovery, and it writes the later count as one warning log line after 1 s passes.

> [!WARNING]
> When the actuator data receive or the command transmit is lost, the actuators cannot receive a stop command, so they keep the last command that they received.

The value of a data kind whose receive status is `Lost` is queried as the last value received.

When the lifecycle changes to `Faulted` because of lost communication, the `error_code` field value is E403 or E404, and the lost data is the item of the `comms_health` field whose
receive status is `Lost` or whose transmit status is `Failed`. The following example prints the names of the lost data in the code that handles the `Faulted` state.

```cpp
const ah2::HandDescription& description = hand.get_description();
ah2::Diagnostics diagnostics(description);
hand.get_diagnostics(diagnostics);

for (std::size_t i = 0; i < description.receive_names.size(); ++i) {
  if (diagnostics.comms_health.receive_status[i] == ah2::CommsStatus::Lost) {
    std::cerr << "receive lost: " << description.receive_names[i] << '\n';
  }
}
for (std::size_t i = 0; i < description.transmit_names.size(); ++i) {
  if (diagnostics.comms_health.transmit_status[i] == ah2::CommsStatus::Failed) {
    std::cerr << "transmit failed: " << description.transmit_names[i] << '\n';
  }
}
```

Look for the cause in the power of the robot hand, the cable connection and the state of the CAN interface ([4. CAN FD setup](04_can_fd_setup.md)). How to control again after you
fix the cause is in [6.9.3 Faulted state](#93-faulted-state).

### 8.7 Control and communication loop state

The `loop_health` field (the `LoopHealth` struct) contains the period and the processing time of the control and communication loop.

| Field | Type | Description | Normal value |
|---|---|---|---|
| `cycles` | `std::uint64_t` | The cumulative number of runs of the control and communication loop | A value that keeps increasing |
| `deadline_misses` | `std::uint64_t` | The number of times that the processing time of one run of the control and communication loop exceeded the control and communication period (2 ms) | A value that does not increase |
| `period_ms` | `double` | The average of the control and communication period measured over the last 1 s | Near 2 ms |
| `compute_ms` | `double` | The processing time of the last run of the control and communication loop | Less than 2 ms |

When the `period_ms` value is 3 ms or more, the `alert` field value becomes `Warn`. When the `deadline_misses` value keeps increasing, check the real-time kernel
settings ([3. Real-time setup](03_real_time_kernel_setup.md)).

### 8.8 Rejected command count

The `rejected_command_count` field is the cumulative number of `set_command()` function calls rejected in the value check. The check conditions are in
[6.5.2.2 Rejected by value](#522-rejected-by-value). A call rejected because of the state ([6.5.2.1 Rejected by state](#521-rejected-by-state)) is not included in the
`rejected_command_count` value.

> [!TIP]
> You can check the contents of chapter 8 with the following example.
>
> - [`16_diagnostics.cpp`](../../cpp/examples/16_diagnostics.cpp): a monitor program that only reads and prints the diagnostic values. It keeps updating and printing the
>   `alert` and `loop_health` fields and the `issue` and `actuator_error_code` fields of the actuators.

## 9. Error checking and recovery

The SDK detects errors in 2 places: the SDK functions that the application calls, and the control and communication loop inside the SDK. The application checks the detected
errors in the following 4 ways.

| How to check | When it happens |
|---|---|
| Exception | A call of an SDK function or constructor fails |
| `false` return | A `set_*()` function or the [`reset_tactile_bias()`](07_cpp_api_reference/hand.md#handreset_tactile_bias) function rejects a request |
| `lifecycle` value `Faulted` | The control and communication loop detects an error |
| Log | The reason for the rejection of a call that returned `false`, and the events that the control and communication loop detected |

The following figure shows the paths by which the application checks the errors detected in the SDK functions and in the control and communication loop through exceptions, the `lifecycle` value and the log.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/error_handling/error_handling_dark.svg">
  <img src="../assets/error_handling/error_handling.svg" alt="The paths from the 2 places where an error starts to the application through exceptions, the lifecycle and the log">
</picture>

### 9.1 Exceptions

Every exception that the SDK throws comes from an SDK function or constructor that the application called, and the type of the exception object is the
[`Exception`](07_cpp_api_reference/types_error.md#exception-class) class. The following functions and constructors throw an exception in the cases listed in the table.

| Function | When it throws an exception |
|---|---|
| [`connect()`](07_cpp_api_reference/hand.md#handconnect)<br>[`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect)<br>[`run()`](07_cpp_api_reference/hand.md#handrun)<br>[`stop()`](07_cpp_api_reference/hand.md#handstop)<br>[`home()`](07_cpp_api_reference/hand.md#handhome)<br>[`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) | A state transition fails |
| The [`HandConfig`](07_cpp_api_reference/types_config.md#handconfig-struct) constructor<br>[`HandManager::create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate)<br>[`get_description(HandModel)`](07_cpp_api_reference/types_description.md#get_description-function) | A field or argument value is out of range (E101 to E103) |
| [`fk_actuator_to_joint()`](07_cpp_api_reference/hand_kinematics.md#fk_actuator_to_joint-function)<br>[`ik_joint_to_actuator()`](07_cpp_api_reference/hand_kinematics.md#ik_joint_to_actuator-function) | The model value is out of range (E103)<br>The array length differs (E109) |
| [`JointPositionCommand::clamp()`](07_cpp_api_reference/types_command.md#jointpositioncommandclamp)<br>[`JointImpedanceCommand::clamp()`](07_cpp_api_reference/types_command.md#jointimpedancecommandclamp) | The length of the `target` field differs from the `active_joint_count` value (E109) |
| [`Taxels::operator[]`](07_cpp_api_reference/types_state.md#taxels-class) | The `index` argument is greater than or equal to `size()` (E110) |
| The `get_*()` query functions of the `Hand` class other than `get_description()` | Called on a `Hand` object that points at a destroyed `HandCore` object (E207)<br>An unexpected exception happened inside the SDK (E901) |

In the `Faulted` state, the only state transition functions that you can call are the `clear_fault()` and `disconnect()` functions.

In a catch block, call the following member functions of the `Exception` object. The `Exception` class inherits from `std::runtime_error`.

| Value | Member function | Use |
|---|---|---|
| Error code | `code()` | To branch the handling by the cause of the failure<br>The cause and the fix for each error code: [13. Error messages and fixes](13_error_messages.md) |
| Error message | `what()` | To write to the application log |

The following example calls the `run()` function before the `connect()` function, and it separates the resulting exception by the return value of the `code()` function.
You compare the error code with a constant of the [`error_code`](07_cpp_api_reference/types_error.md#error_code-namespace) namespace.

```cpp
try {
  hand.run();
} catch (const ah2::Exception& error) {
  std::cerr << error.what() << '\n';
  if (error.code() == ah2::error_code::kNotConnected) {
    hand.connect();   // the exception was thrown because the hand is not connected, so connect and then call run() again
    hand.run();
  }
}
```

When you call the `run()` function before the `connect()` function, the `what()` function returns the following string.

```text
[left] [E202] cannot run hand: not connected
```

To decide whether the failure can be recovered by retrying the same call, pass the exception object or the error code to the
[`can_reconnect()`](07_cpp_api_reference/types_error.md#can_reconnect-function) function of the `ah2` namespace. The actions for the return value and the error code are as follows.

| `can_reconnect()` | Error code | Action |
|---|---|---|
| `true` | E3xx, E401, E403, E404 | Check the cable, the power and the CAN interface, fix the cause, and connect again<br>`Disconnected` state: the `connect()` function<br>`Connected` state: the `run()` function<br>`Faulted` state: the `clear_fault()` function |
| `false` | E1xx, E2xx | Fix the argument values, the `HandConfig` field values or the call order in the application code |
| `false` | E402, E5xx | Perform the fix in [13. Error messages and fixes](13_error_messages.md) and then recover with the `clear_fault()` function |
| `false` | E6xx, E9xx | An SDK internal error, so contact us |

The `can_reconnect()` function decides from the error code alone. You check whether connecting again succeeded by whether the `connect()` function or the `clear_fault()`
function throws an exception. When the `connect()` function throws an exception, the lifecycle is `Disconnected`, and when the `clear_fault()` function throws an exception, the lifecycle from before the call stays.

### 9.2 Rejections

The following functions return `false` when they reject a request, and the SDK writes the reason for the rejection to the log.

- [`set_command()`](07_cpp_api_reference/hand.md#handset_command)
- [`set_max_effort()`](07_cpp_api_reference/hand.md#handset_max_effort)
- [`set_controller_config()`](07_cpp_api_reference/hand.md#handset_controller_config)
- [`set_workspace_clamp()`](07_cpp_api_reference/hand.md#handset_workspace_clamp)
- [`set_tactile_bias()`](07_cpp_api_reference/hand.md#handset_tactile_bias)
- `reset_tactile_bias()`

In the `Faulted` state, the `set_command()`, `set_tactile_bias()` and `reset_tactile_bias()` functions reject the request. The `set_max_effort()`,
`set_controller_config()` and `set_workspace_clamp()` functions accept the request even in the `Faulted` state.

The following example shows the log that the SDK wrote for rejected calls.

```text
[left] [E205] cannot set command: not homed
[left] [E107] cannot set controller config: joint impedance stiffness must be finite and in [0, 1]
```

### 9.3 Faulted state

When the control and communication loop detects an error, it changes the lifecycle to `Faulted`. The error code for each cause is in
[13.1.3 Calls refused in Faulted](13_error_messages.md#13-calls-refused-in-faulted), and the error code of the cause that changed the lifecycle of the robot hand to
`Faulted` is in the `error_code` field of the [`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics-struct) struct.

To detect a change to the `Faulted` state that happens while you are not calling an SDK function, call the
[`get_lifecycle()`](07_cpp_api_reference/hand.md#handget_lifecycle) function periodically.

To control again from the `Faulted` state, follow this sequence.

1. Check the fix in [13. Error messages and fixes](13_error_messages.md) with the `error_code` field value. If the fix is
   only to call the `clear_fault()` function, go to step 2.
2. Call the `clear_fault()` function. When it succeeds, the lifecycle is `Connected`.
3. Call the `run()` function. When the `auto_home` field is `false`, you must also call the `home()` function before commands are accepted.

The following example calls step 2 and step 3.

```cpp
hand.clear_fault();   // the lifecycle is Connected when it succeeds
hand.run();           // with auto_home=true, the run() function finishes homing and then returns
```

- When the `clear_fault()` function that you called in the `Faulted` state fails, the error code of the failure becomes the new `error_code` value and the lifecycle stays
  `Faulted`. The `homing_state` field value is the value from before the `clear_fault()` function call when the failure is E3xx, and `NotRun` for any other failure.
  Fix the cause and call it again.
- The SDK does not leave the `Faulted` state by itself. To retry automatically, the application passes the `error_code` field to the
  `can_reconnect()` function to decide, and then calls the `clear_fault()` function.
- The `max_effort` value, the controller settings and the tactile bias stay.

The `clear_fault()` function that you called in the `Connected` state clears only the actuator errors and keeps the connection, and it does not change the `homing_state` field. When the
`run()` function throws an E502 exception, call the `clear_fault()` function in the `Connected` state to clear the actuator errors.

### 9.4 Log

The SDK writes the reason for the rejection of a call that returned `false` and the events that the control and communication loop detected to the log. An exception that the SDK throws is not written to the log, so the
application writes the `what()` string of the exception to its own log. The log is output to the following 3 sinks.

| Sink | Setting function | Where it is output |
|---|---|---|
| Console | [`set_log_level()`](07_cpp_api_reference/logging.md#set_log_level-function) | The terminal (`stderr`) |
| File | [`set_log_directory()`](07_cpp_api_reference/logging.md#set_log_directory-function) | The log file<br>Default folder: `~/.aidin_hand/log` |
| Callback | [`set_log_callback()`](07_cpp_api_reference/logging.md#set_log_callback-function) | The callback of the application |

To output the log to an application logger, set a callback with the `set_log_callback()` function. The settings of each sink and the log format are in
[8. C++ logging](08_cpp_logging.md).

### 9.5 Recovery

Recovery (reaching the `Running` state) is the process of calling the state transition functions again after a call failed or the lifecycle changed to `Faulted`. When the
`auto_home` field is `false`, you must also call the `home()` function after you reach the `Running` state before commands are accepted.

#### 9.5.1 Next call by lifecycle

When you recover, you call the next function according to the value that the `get_lifecycle()` function returns. The success and failure columns are the lifecycle after the call.

| Current lifecycle | Next call | Success | Failure |
|---|---|---|---|
| `Faulted` | `clear_fault()` (the sequence in [6.9.3 Faulted state](#93-faulted-state)) | `Connected` | `Faulted`. The error code of the failure is the new cause |
| `Disconnected` | `connect()` | `Connected` | `Disconnected` |
| `Connected` | `run()` | `Running` | `Connected`<br>`Faulted` when the SDK does not receive the stop confirmation |
| `Running` | None. Recovery is complete | - | - |

A state transition function returns when it confirms the transition, and it throws an exception when it cannot confirm within the time limit. The time limit of each function is in the time limit column of
[6.2.2 State transition calls](#22-state-transition-calls). While a state transition function is being called, the application
loop does not advance to the next cycle.

#### 9.5.2 Recovery decision

The SDK does not leave the `Faulted` state by itself. There are the following 3 application structures, depending on who decides to start the recovery.

| Recovery decision | Behavior | Example |
|---|---|---|
| The application decides automatically | `can_reconnect()` function returns `true`: in the next cycle, call again from the function in the [6.9.5.1 Next call by lifecycle](#951-next-call-by-lifecycle) table<br>`can_reconnect()` function returns `false`: end the application loop | [`17_fault_recovery.cpp`](../../cpp/examples/17_fault_recovery.cpp)<br>[`18_self_managed.cpp`](../../cpp/examples/18_self_managed.cpp) |
| A person or a higher-level program decides | Transmits the lifecycle and the error code to the higher-level program<br>Calls one state transition function for each external request | [`19_external_server.cpp`](../../cpp/examples/19_external_server.cpp)<br>[`19_external_client.cpp`](../../cpp/examples/19_external_client.cpp) |
| An application that does not retry | Ends the program on a failure<br>Run it again after you fix the cause | [`20_exit_on_failure.cpp`](../../cpp/examples/20_exit_on_failure.cpp) |

The following example is the application loop for the case where the application decides automatically. In every cycle it calls the remaining state transition functions according to the lifecycle, and
then passes a command, and on a failure it decides with the `can_reconnect()` function whether to retry.

```cpp
ah2::JointPositionCommand command(hand.get_description());
ah2::Diagnostics diagnostics(hand.get_description());
bool retry_allowed = false;   // call the clear_fault() function only after the cause of the failure is judged

while (!g_shutdown.load()) {
  try {
    switch (hand.get_lifecycle()) {
      case ah2::HandLifecycle::Faulted:
        if (!retry_allowed) break;
        hand.clear_fault();
        hand.run();
        break;
      case ah2::HandLifecycle::Disconnected: hand.connect(); [[fallthrough]];
      case ah2::HandLifecycle::Connected:    hand.run();     break;
      case ah2::HandLifecycle::Running:      break;
    }
    fill_next_command(command);
    if (hand.set_command(command)) {
      retry_allowed = false;
    } else if (hand.get_lifecycle() == ah2::HandLifecycle::Faulted) {
      hand.get_diagnostics(diagnostics);
      if (!ah2::can_reconnect(diagnostics.error_code)) break;   // connecting again does not fix it, so end the loop
      retry_allowed = true;
    }
  } catch (const ah2::Exception& error) {
    if (!ah2::can_reconnect(error)) break;
    retry_allowed = true;
  }
  wait_next_period();
}
```

- The example assumes the `auto_home` field is `true`, so the `run()` function finishes homing and then returns.
- In the cycle in which the loop first sees the `Faulted` state, it does not call the `clear_fault()` function. It judges the cause of the `false` that the `set_command()`
  function returned with the `can_reconnect()` function, and calls the `clear_fault()` function in the next cycle.
- When another thread calls the `stop()` function, the `run()` function returns without an exception and the `set_command()` function returns `false`. The lifecycle is not `Faulted`,
  so the loop does not end, and it calls the `run()` function again in the next cycle.

A program that does not retry declares the [`HandManager`](07_cpp_api_reference/hand_manager.md#handmanager-class) object outside the `try`. Even when an exception leaves the `try`,
the destruction of the `HandManager` object confirms the stop and closes the connection ([6.10 Program exit](#10-program-exit)).

## 10. Program exit

When the [`HandManager`](07_cpp_api_reference/hand_manager.md#handmanager-class) object goes out of scope, or when you call the
[`destroy()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy) or
[`destroy_all()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy_all) function, the SDK confirms the stop and then closes the connection. What happens when the program ends with `exit()` or an
uncaught exception without destroying the objects is in
[`~HandManager()`](07_cpp_api_reference/hand_manager.md#handmanagerhandmanager-1).

The [`connect()`](07_cpp_api_reference/hand.md#handconnect) function installs the signal handler of the SDK for the signals for which the application has not installed a signal handler.
The behavior when a signal is received is as follows.

| Signal handler of the application | When a signal is received |
|---|---|
| A signal that the application did not install a handler for | The signal handler of the SDK sends a stop to the robot hand in the `Running` state<br>Then it runs the default action of the signal |
| A signal that the application installed a handler for | Only the signal handler of the application runs |

The target signals (`SIGINT`, `SIGTERM`, `SIGTSTP` and so on) and the default action of each signal are in the reference of the `connect()` function.

Let the signal handler of the application only set a shutdown request flag, and let the `HandManager` object be destroyed after the application loop ends. The following example installs signal handlers
that only set a shutdown request flag.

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
> When one of the following happens in the `Running` state, the SDK cannot send a stop and the actuators can keep the last command, so you must cut the power of the robot hand to
> stop it.
>
> - `SIGKILL` or `SIGSTOP` is received, or the program ends with the `_exit()` function
> - A debugger pauses the program
> - The thread of the control and communication loop ends abnormally
> - The PC power is cut, or the CAN cable or the adapter is unplugged
