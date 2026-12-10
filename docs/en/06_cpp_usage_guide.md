[← AIDIN Hand Gen2 SDK](../../README.md) | English | [한국어](../ko/06_cpp_usage_guide.md)

# C++ usage guide

The AIDIN Hand Gen2 is a robot hand that moves 21 joints (16 active and 5 passive) with 16 actuators
across five fingers, and it carries tactile sensors on the fingertips, the finger segments, and the
palm. This document explains how you connect the SDK to an application and control the robot hand.
Complete [5. Build and installation](05_sdk_build_and_install.md) first.

Every symbol lives in the `aidin_hand2` namespace, and the code in this document uses `ah2` as an
alias. For the list of symbols and fields, see [7. C++ API Reference](07_cpp_api_reference.md).

The examples are in [`cpp/examples/`](../../cpp/examples) and the SDK build produces them, so run the
executable of the same name under `cpp/build/`. The defaults of the 3 arguments are `right`, `can0`
and `gen2`.

```bash
./cpp/build/04_homing left can0 gen2b      # [right|left] [interface] [gen2|gen2b]
```

Every example prints its results to the terminal. On `Ctrl-C` or `Ctrl-Z` it ends in this order:
leave the loop → confirm the stop → disconnect → exit. The first comment of each file states
what the example demonstrates and whether the AIDIN Hand Gen2 actually moves, so read it before you
run it.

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
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[7.1 Actuators and joints](#71-actuators-and-joints)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[7.2 TactileState](#72-tactilestate)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[7.3 CommandedState](#73-commandedstate)<br>
&nbsp;&nbsp;[**8. Diagnostics**](#8-diagnostics)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.1 Actuator errors](#81-actuator-errors)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.2 Communication loss](#82-communication-loss)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.3 Diagnostic record](#83-diagnostic-record)<br>
&nbsp;&nbsp;[**9. Error handling**](#9-error-handling)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.1 Exceptions and rejections](#91-exceptions-and-rejections)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.2 Detecting a failure](#92-detecting-a-failure)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.3 Recovery patterns](#93-recovery-patterns)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.3.1 Self-managed lifecycle](#931-self-managed-lifecycle)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.3.2 Externally managed lifecycle](#932-externally-managed-lifecycle)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.3.3 Exit on failure](#933-exit-on-failure)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.4 Recovering from Faulted](#94-recovering-from-faulted)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.5 When the program ends](#95-when-the-program-ends)

## 1. HandManager and Hand

### 1.1 Types

The SDK reaches the AIDIN Hand Gen2 through
[`HandManager`](07_cpp_api_reference/hand_manager.md#handmanager) and
[`Hand`](07_cpp_api_reference/hand.md#hand). `HandCore` is the internal SDK object in charge of the
robot hand's connection, state and control, and you reach it only through `Hand`.

- `HandManager`: the factory that creates and destroys a `HandCore`. It returns a `Hand`
- `Hand`: a handle that references one `HandCore`. It connects, controls, configures, and queries

### 1.2 HandConfig

[`HandConfig`](07_cpp_api_reference/types_config.md#handconfig) configures how a `Hand` behaves.
The constructor takes the `interface_name`, `hand_side` and `hand_model` fields, and the remaining
fields have defaults.

```cpp
// Example values. The table below lists the defaults
ah2::HandConfig config{"can0", ah2::HandSide::Left, ah2::HandModel::Gen2};  // the 3 constructor arguments are required
config.auto_home              = false;
config.rt_cpu_affinity        = -1;
config.disabled_actuators     = {};                                   // for example, {3, 7}
config.connection_mode        = ah2::ConnectionMode::TactileIncluded;
config.actuator_safety_policy = ah2::SafetyPolicy::Safe;
config.tactile_safety_policy  = ah2::SafetyPolicy::Safe;
```

| Field | Default | Description |
|---|---|---|
| `interface_name` | required | The name of the CAN interface |
| `hand_side` | required | Which side the robot hand is, left or right |
| `hand_model` | required | The robot hand's model (`Gen2` or `Gen2B`) |
| `auto_home` | `true` | [`run()`](07_cpp_api_reference/hand.md#handrun) also homes. Skipped when the `homing_state` value is `Succeeded` |
| `rt_cpu_affinity` | `-1` | The CPU to pin the control and communication loop thread to. `-1` pins nothing |
| `disabled_actuators` | `{}` | The [actuator index](07_cpp_api_reference/types_description.md#actuator-index) values that the SDK leaves out of operation |
| `connection_mode` | `TactileIncluded` | The CAN frames that the SDK uses |
| `actuator_safety_policy` | `Safe` | The safety policy that the SDK applies to actuator errors |
| `tactile_safety_policy` | `Safe` | The safety policy that the SDK applies to tactile frame loss |

The `disabled_actuators` field names the actuators that the SDK leaves unpowered. Use it when you
run the robot hand while excluding an actuator that is physically absent, or one that you do not
use for now because it has failed.
List the actuators **by finger** whenever you can.

Choose the value of the `connection_mode` field as follows
([`ConnectionMode`](07_cpp_api_reference/types_config.md#enum-connectionmode)).

- `TactileIncluded` (default): a robot hand with tactile sensors
- `TactileExcluded`: a robot hand without tactile sensors, or when you do not use the tactile values
- `TactileOnly`: when you read only the tactile values without the actuators. The SDK rejects
  [`run()`](07_cpp_api_reference/hand.md#handrun) and [`home()`](07_cpp_api_reference/hand.md#handhome)

The `actuator_safety_policy` field sets the safety policy that the SDK applies to actuator errors, and
the `tactile_safety_policy` field sets the safety policy for tactile frame loss. The result of each value is
below, and [`SafetyPolicy`](07_cpp_api_reference/types_config.md#enum-safetypolicy) gives the
behavior case by case.

- `Safe` (default): rejects `run()` and `home()` if an actuator error is present or the tactile
  frames are lost when you call them. `Faulted` when the 3rd actuator error occurs while `Running` or
  when an actuator error does not clear within 100 ms. Does not count `UnderVoltageError`
- `StrictSafe`: the same as `Safe`, and counts `UnderVoltageError` too. `Faulted` when the tactile
  frames are lost while `Running`
- `LooseSafe`: keeps running despite actuator errors. Does not wait for the tactile frames

> [!WARNING]
> If `actuator_safety_policy` is `LooseSafe`, the robot hand does not stop even when actuator errors
> repeat. Use it only for development and hardware checks. The SDK writes a warning log when it
> connects.

### 1.3 Create and destroy

[`create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate) creates a `HandCore` and returns a `Hand` that references that `HandCore`.
[`connect()`](07_cpp_api_reference/hand.md#handconnect) opens the CAN connection.

```cpp
void grip(ah2::Hand& hand);   // a Hand can only be moved, so pass it to other functions by reference

ah2::HandManager manager;
ah2::Hand hand = manager.create(config);
```

- [`destroy()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy),
  [`destroy_all()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy_all) or destruction of the
  manager: stop confirmation if `Running` → disconnect → the `Hand` becomes invalid (later
  method calls throw)
- [6.9.5 When the program ends](#95-when-the-program-ends) covers a program that ends without
  destroying the hand.
- You can call the methods of a `Hand` from several threads, and the state transition functions run
  one at a time.

One `HandManager` can own several `HandCore` instances. To make 2 robot hands, call `create()` twice
with settings that differ in the `interface_name` and
`hand_side` fields. The following example makes 2 robot hands of different models.

```cpp
ah2::HandConfig left_config{"can0", ah2::HandSide::Left, ah2::HandModel::Gen2};
ah2::HandConfig right_config{"can1", ah2::HandSide::Right, ah2::HandModel::Gen2B};
ah2::Hand left  = manager.create(left_config);
ah2::Hand right = manager.create(right_config);
```

### 1.4 HandDescription

Every array of the state, the commands, the settings, the diagnostics and the kinematics is a
`std::vector`, and the [`HandDescription`](07_cpp_api_reference/types_description.md#handdescription)
of each hand model decides its length and order. Set an array length from the count fields of the
`HandDescription` instead of a number.

Read the `HandDescription` with [`get_description()`](07_cpp_api_reference/hand.md#handget_description)
of the `Hand`, and build commands and states from it as follows.

```cpp
const ah2::HandDescription& description = hand.get_description();

ah2::JointPositionCommand command(description);   // target of length active_joint_count, all 0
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
| `tactile_areas` | The tactile areas that the hand model has, and their order | `Thumb` to `Baby`, `Palm` |
| `frame_names` | The order of `link_health` and the frame names | 12 |

To read a `HandDescription` without a `Hand`, pass a `HandModel` to the free function
[`get_description()`](07_cpp_api_reference/types_description.md#get_description).

```cpp
const ah2::HandDescription& description = ah2::get_description(ah2::HandModel::Gen2B);
```

> [!TIP]
> The following examples run what this chapter describes.
>
> - [`01_create_and_destroy.cpp`](../../cpp/examples/01_create_and_destroy.cpp): shows that a handle
>   throws an exception after `destroy()`. It runs without a robot hand.
> - [`02_two_hands.cpp`](../../cpp/examples/02_two_hands.cpp): prints the cycles of 2 robot hands,
>   which advance independently of one another.

## 2. Lifecycle

### 2.1 Lifecycle states

The lifecycle of a [`Hand`](07_cpp_api_reference/hand.md#hand) is one of the following 4 states
that the [`HandLifecycle`](07_cpp_api_reference/types_state.md#enum-handlifecycle) enum defines.
Read the current lifecycle with [`get_lifecycle()`](07_cpp_api_reference/hand.md#handget_lifecycle).

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/lifecycle/lifecycle_dark.svg">
  <img src="../assets/lifecycle/lifecycle.svg" alt="Hand lifecycle state transitions">
</picture>

| State | Description |
|---|---|
| `Disconnected` | The CAN socket is not open. Right after `create()`, after `disconnect()` |
| `Connected` | Receives frames but sends nothing (no torque). After `stop()` |
| `Running` | The SDK has confirmed the actuator enable and sends control commands |
| `Faulted` | The SDK has stopped communication and control on an error ([6.9.2 Detecting a failure](#92-detecting-a-failure)). Left only through `clear_fault()` or `disconnect()` |

The value that `get_lifecycle()` returns is an observed value, not a requested one. For example, the
hand stays `Connected` until `run()` confirms the enable.

### 2.2 State transition calls

A state transition function returns only after it confirms the action that it requested.

| Method | Precondition | Postcondition | Confirmation | Timeout |
|---|---|---|---|---|
| [`connect()`](07_cpp_api_reference/hand.md#handconnect) | `Disconnected` | `Connected` | Every frame that the `connection_mode` field sets arrives | 10 s |
| [`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect) | Any state | `Disconnected` | Actuator stop if the hand was `Running` | 1000 ms |
| [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) | `Connected` · `Faulted` | `Connected` | (Reconnect if the hand was `Faulted`) → actuator error clear | 10 s + 1 s |
| [`run()`](07_cpp_api_reference/hand.md#handrun) | `Connected` | `Running` | Actuator enable | 4000 ms |
| [`stop()`](07_cpp_api_reference/hand.md#handstop) | `Running` | `Connected` | Actuator stop | 1000 ms |
| [`home()`](07_cpp_api_reference/hand.md#handhome) | `Connected` · `Running` | `Running` | Actuator enable and homing completion | Per step |

- A call from a state outside the precondition column throws an E2xx exception
  ([13.3 E2xx Call order](13_error_messages.md#3-e2xx-call-order)). In `Faulted` it throws the code
  of the cause that made the hand `Faulted` ([13.1.3 Calls refused in Faulted](13_error_messages.md#13-calls-refused-in-faulted)).
- If the hand is already in the postcondition, the call succeeds without doing anything.

> [!NOTE]
> You can call the setting functions
> ([`set_max_effort()`](07_cpp_api_reference/hand.md#handset_max_effort) and
> [`set_controller_config()`](07_cpp_api_reference/hand.md#handset_controller_config)) and the query
> functions whose names start with `get_` from every lifecycle state, `Faulted` included.

### 2.3 Transition failure

`run()` succeeds when every actuator enables, except the actuators that the `disabled_actuators`
field names and the actuators that report an error.

If a state transition function cannot confirm its condition within the time limit, it throws an
exception. If the hand becomes `Faulted` while it waits, it throws at once without waiting for the time
limit. The lifecycle after the failure is as follows.

- `connect()` fails: `Disconnected`
- `run()` or `home()` fails: command `Idle` → stop confirmation → `Connected`
- `stop()` fails, or `run()` or `home()` cannot confirm the stop either: `Faulted`

A second call to the same function does not continue the previous call. **It checks again from the
start against the lifecycle and the actuator state at the moment of the new call.**

> [!TIP]
> The following example runs what this chapter describes.
>
> - [`03_lifecycle_walkthrough.cpp`](../../cpp/examples/03_lifecycle_walkthrough.cpp): offers the
>   transition calls behind number keys. Every call is available from every lifecycle, so you see
>   the refusals as well, and the state line keeps refreshing, so disconnecting the CAN cable shows
>   the transition to `Faulted`.

## 3. Homing

Homing is the procedure that pushes each finger to its hard stop to set the origin. Until the
[`homing_state`](07_cpp_api_reference/types_state.md#enum-homingstate) field becomes `Succeeded`,
[`set_command()`](07_cpp_api_reference/hand.md#handset_command) rejects every command other than
[`Idle`](07_cpp_api_reference/types_command.md#idle) and returns `false`. The SDK log records the line
`[E205] cannot set command: not homed`.

> [!WARNING]
> If something blocks a finger from extending fully, the SDK takes the blocked point as the hard
> stop, and `homing_state` becomes `Succeeded` with a shifted origin. Clear the surroundings before
> homing and do not touch the robot hand until homing completes.

[`home()`](07_cpp_api_reference/hand.md#handhome) waits until homing completes, and it throws an
exception on failure. The following example handles that exception.

```cpp
try {
  hand.home();
} catch (const ah2::Exception& error) {
  // for E504, check the step and the actuator index in the message
}
```

- When you call it from `Connected`, homing enables the actuators and the hand becomes `Running`, so
  you do not need to call [`run()`](07_cpp_api_reference/hand.md#handrun) first.
- If the `auto_home` field is `true` (the default), `run()` also homes. When the `homing_state`
  value is not `Succeeded`, even a `run()` call from `Running` starts homing.
- On success: the `homing_state` value becomes `Succeeded` and the log records `homing complete`.
  Every actuator holds encoder count `1000`.
- On failure: the `homing_state` value becomes `Failed` and `home()` throws an exception
  ([13.6 E5xx Actuator](13_error_messages.md#6-e5xx-actuator)).
- You can call `set_command()` from another thread while `home()` waits. The SDK rejects a command
  other than `Idle` sent before homing ends, and does not send that command after homing ends either.
- After [`connect()`](07_cpp_api_reference/hand.md#handconnect) and after
  [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) from `Faulted`, the `homing_state`
  value is `NotRun`, so home again.

> [!TIP]
> The following example runs what this chapter describes.
>
> - [`04_homing.cpp`](../../cpp/examples/04_homing.cpp): sends a joint command before homing, which
>   the SDK rejects so that `set_command()` returns `false`, then sends the same command after
>   homing, which the SDK accepts. It prints the encoder counts from before and after as well.

## 4. Control settings

You can set the max effort and the controller configuration whatever the lifecycle is, and they
survive [`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect) and
[`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault).

### 4.1 Max effort

The max effort is the upper bound of the actuator effort. Its unit is 0.1% of the rated current
(400 mA), its default is `1000` (400 mA), and the SDK clamps a value outside `[0, 2000]` to that
range and applies it.

Set the bound with [`set_max_effort()`](07_cpp_api_reference/hand.md#handset_max_effort). To apply the same value to every actuator, pass a single
`double`.

```cpp
hand.set_max_effort(1000.0);
```

To apply a different value per actuator, pass a `std::vector<double>` of length `actuator_count`.
The following example applies `1000` to the thumb actuators and `800` to the other actuators.

```cpp
const ah2::HandDescription& description = hand.get_description();

std::vector<double> max_effort(description.actuator_count, 800.0);
for (std::size_t a = 0; a < description.actuator_count; ++a) {
  if (description.actuator_finger[a] == ah2::Finger::Thumb) max_effort[a] = 1000.0;
}
hand.set_max_effort(max_effort);
```

If a value is NaN or Inf, or the vector length is not `actuator_count`, `set_max_effort()` leaves the bound
unchanged and returns `false`. Read the value in effect with
[`get_max_effort()`](07_cpp_api_reference/hand.md#handget_max_effort).

### 4.2 Controllers

Change the controller configuration by passing a
[`JointPositionConfig`](07_cpp_api_reference/types_config.md#jointpositionconfig) or a
[`JointImpedanceConfig`](07_cpp_api_reference/types_config.md#jointimpedanceconfig) to
[`set_controller_config()`](07_cpp_api_reference/hand.md#handset_controller_config). The new setting
takes effect from the next cycle. In the following cases, `set_controller_config()` keeps the previous
settings and returns `false`.

- A `cutoff_freq` or `deadband` value is non-finite or negative
- The `stiffness` field holds a non-finite value or a value outside 0 to 1, or its length is not
  `active_joint_count`

#### 4.2.1 Joint position controller

The joint position controller turns a joint angle command into an actuator position. A deadband and
a low-pass filter on the input remove noise and discontinuous changes. The following example sets
the default values as they are.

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

Read the values in effect with [`get_joint_position_config()`](07_cpp_api_reference/hand.md#handget_joint_position_config).

#### 4.2.2 Joint impedance controller

The joint impedance controller sends an actuator effort proportional to the difference between the
command angle and the measured angle. Use it when you let a finger yield to an external force or
adjust the grip force. The `stiffness` field is 0 to 1 per active joint.

Build a `JointImpedanceConfig` from the
[`HandDescription`](07_cpp_api_reference/types_description.md#handdescription). The `stiffness` field
is in active joint order, so to pick an entry by joint name, get the joint index from the
`active_joints` field and look up the name in the `joint_names` field.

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

Read the values in effect with
[`get_joint_impedance_config()`](07_cpp_api_reference/hand.md#handget_joint_impedance_config).

> [!TIP]
> The following examples run what this chapter describes, one file per controller.
>
> - [`05_max_effort.cpp`](../../cpp/examples/05_max_effort.cpp): prints the measured current rising
>   with the limit, and a value outside `[0, 2000]` being limited to that range instead of rejected.
> - [`06_position_controller.cpp`](../../cpp/examples/06_position_controller.cpp): prints, side by
>   side, the value sent to the robot hand for one step input under each filter setting.
> - [`07_impedance_controller.cpp`](../../cpp/examples/07_impedance_controller.cpp): raises the
>   `stiffness` value of the index finger's j2 through 0.2, 0.5 and 1 and prints the effort sent to
>   the robot hand rising.

## 5. Command

### 5.1 Command types

The SDK divides commands into 5 structs, and you send one of them by passing it to
[`set_command()`](07_cpp_api_reference/hand.md#handset_command). Send a command once the hand is
`Running` and homing has finished, and the fingers move when you send it. For how long a command
that you sent stays in effect, see [6.5.3 Command lifetime](#53-command-lifetime).

| Command struct | Input | Sent to actuators |
|---|---|---|
| [`JointPositionCommand`](07_cpp_api_reference/types_command.md#jointpositioncommand) | Joint position [rad] | Actuator position |
| [`JointImpedanceCommand`](07_cpp_api_reference/types_command.md#jointimpedancecommand) | Joint position [rad] | Actuator effort |
| [`ActuatorPositionCommand`](07_cpp_api_reference/types_command.md#actuatorpositioncommand) | Actuator position [encoder count] | Actuator position |
| [`ActuatorEffortCommand`](07_cpp_api_reference/types_command.md#actuatoreffortcommand) | Actuator effort [0.1% of the rated current] | Actuator effort |
| [`Idle`](07_cpp_api_reference/types_command.md#idle) | none | Actuator effort `0` |

Build the 4 commands that have a `target` field from the
[`HandDescription`](07_cpp_api_reference/types_description.md#handdescription). They have no default
constructor. [1.2 Joints and actuators](01_specification.md#2-joints-and-actuators) gives the name
and the order at each index.

In the following examples, `description` is the result of `hand.get_description()`.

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

The `target` of a `JointImpedanceCommand` is also in rad, and the same `target` makes the SDK send
an actuator effort rather than an actuator position.

```cpp
ah2::JointImpedanceCommand joint_impedance(description);
joint_impedance.target = joint_position.target;
hand.set_command(joint_impedance);
```

The `target` of an `ActuatorPositionCommand` is in encoder counts, and it does not pass through a
controller. The following values give the same posture as the `joint_position` command above in Gen2
encoder counts. The SDK sends a value below `1000` as `1000`.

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

The `target` of an `ActuatorEffortCommand` is in units of 0.1% of the rated current. The following
example sends `300` to every actuator.

```cpp
ah2::ActuatorEffortCommand actuator_effort(description);
actuator_effort.target.assign(description.actuator_count, 300.0);
hand.set_command(actuator_effort);
```

To end the control, call [`stop()`](07_cpp_api_reference/hand.md#handstop). `stop()` waits until it
confirms the actuators' stop, and you must call `run()` to control the robot hand again.

`Idle` is the command to send inside a control loop to take the force off while the hand stays
`Running`, and it sends an effort of `0` to every actuator. Unlike `stop()`, `set_command()` returns at
once, and the next command needs no `run()` before it.

```cpp
hand.set_command(ah2::Idle{});
```

The joint and the actuator at the same index do not correspond to each other.
[6.6 Kinematics](#6-kinematics) covers the conversion between joint space and actuator space.

### 5.2 Validation and clamp

`set_command()` runs these steps in order, then accepts the command and returns `true`: length check
→ state check → value check → projection into the joint range (joint commands).
`true` means that the SDK uses the command from the next cycle, not that the fingers reached the target.

If any check fails, `set_command()` rejects the command and returns `false`. The SDK does not send the
rejected command and **keeps sending the previous command.** The SDK log records the reason
([6.9.1 Exceptions and rejections](#91-exceptions-and-rejections)).

```cpp
if (!hand.set_command(joint_position)) {
  // the previous command keeps going out. The SDK log has the reason
}
```

#### 5.2.1 Rejected by state

`set_command()` accepts a command when the `lifecycle` field is `Running` and the `homing_state` field
is `Succeeded`. It accepts `Idle` when the `lifecycle` field is `Running`. Otherwise it rejects the
command.

| State | Code |
|---|---|
| `lifecycle` is `Disconnected` | E202 |
| `lifecycle` is `Connected`, including before `run()` confirms the enable | E204 |
| `lifecycle` is `Running` and `homing_state` is not `Succeeded` | E205. `Idle` is accepted |
| `lifecycle` is `Faulted` | The code of the event that made the hand `Faulted` ([6.9.2 Detecting a failure](#92-detecting-a-failure)) |

The cause and the fix for each code are in [13.3 E2xx Call order](13_error_messages.md#3-e2xx-call-order).

#### 5.2.2 Rejected by value

If the `target` holds a NaN or an Inf, or the `target` of an `ActuatorPositionCommand` holds a value
outside the `int32` range, `set_command()` rejects the command. The `rejected_command_count`
field of [`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics) grows by 1 and the SDK
writes a warning log. Check that the `target` is finite after you compute it and before you send it.

#### 5.2.3 Workspace clamp

For a joint command that passes the value check, the SDK projects the `target` into the reachable
range of each finger and then accepts the command. [12. Joint limits](12_workspace_limits.md)
describes the range model. To see the result of the projection before you send the command, call
[`clamp()`](07_cpp_api_reference/types_command.md#jointpositioncommandclamp) as in
`command.clamp(description)`.

> [!WARNING]
> The SDK sends a command inside the joint range as it is, even when the posture makes fingers touch
> each other or an object. Apply limits on collision, velocity, and force in the application.

### 5.3 Command lifetime

- A command stays in effect until `set_command()` accepts the next command. A rejected command does
  not change the previous command.
- Once the hand leaves `Running`, the SDK resets the command to `Idle`. When the hand returns to
  `Running`, the SDK applies the command in the table below first, so send the command that you need again.

| Path into `Running` | First command applied |
|---|---|
| [`run()`](07_cpp_api_reference/hand.md#handrun) | An `ActuatorPositionCommand` that holds the measured position at the moment of the enable |
| Homing succeeds | An `ActuatorPositionCommand` that holds every actuator at encoder count `1000` |

> [!TIP]
> The following examples run what this chapter describes, one file per command type.
>
> - [`08_idle.cpp`](../../cpp/examples/08_idle.cpp): prints the rejection of an `Idle` sent
>   in `Connected`, the difference in measured current and velocity between `Idle` and `stop()`, and the
>   command the hand starts from when it returns to `Running`.
> - [`09_joint_position.cpp`](../../cpp/examples/09_joint_position.cpp): sends a good, an
>   out-of-range and a NaN `target` in turn to show that the SDK projects and accepts the out-of-range
>   `target`, and rejects the NaN `target` so that `set_command()` returns `false`.
> - [`10_joint_impedance.cpp`](../../cpp/examples/10_joint_impedance.cpp): sends the same `target`
>   as a `JointPositionCommand` and a `JointImpedanceCommand` and prints how the `setpoint_mode` and
>   `setpoint` fields differ.
> - [`11_actuator_position.cpp`](../../cpp/examples/11_actuator_position.cpp): shows the `target`
>   reaching the robot hand as it is from the first cycle, and the `int32` range check.
> - [`12_actuator_effort.cpp`](../../cpp/examples/12_actuator_effort.cpp): prints the direction for
>   each sign, and the value that applies when you send a value above the limit.

## 6. Kinematics

The kinematics functions are free functions that convert between joint space and actuator space.
You can call them without a [`Hand`](07_cpp_api_reference/hand.md#hand), so use them to check a target before you send a command,
or to convert recorded encoder values into joint angles later.

### 6.1 Conversion functions

The conversion functions take the hand model you put into `HandConfig` as their first argument, and
the lengths of their input and output follow the
[`HandDescription`](07_cpp_api_reference/types_description.md#handdescription) of that model.

| Function | Input | Output |
|---|---|---|
| [`fk_actuator_to_joint()`](07_cpp_api_reference/hand_kinematics.md#fk_actuator_to_joint) | encoder count, length `actuator_count` | rad, length `joint_count` |
| [`ik_joint_to_actuator()`](07_cpp_api_reference/hand_kinematics.md#ik_joint_to_actuator) | rad, length `active_joint_count` | encoder count, length `actuator_count` |

The following example converts a command into an actuator position and then back into joint
angles. The conversion functions write the result into the last argument. Make the output vectors once outside the loop and
pass them on every call.

```cpp
std::vector<int>    encoder;   // made once, outside the loop
std::vector<double> joints;

// every cycle
ah2::ik_joint_to_actuator(config.hand_model, command.target, encoder);
ah2::fk_actuator_to_joint(config.hand_model, encoder, joints);
```

If you pass the same encoder values to `fk_actuator_to_joint()`, you get the same result as the
`joints.position_rad` field of `HandState`.

### 6.2 Active and passive joints

The active joints are the joints whose angles you set with a command, and the passive joints are the
joints that you cannot set. The `active_joints` field of the `HandDescription` holds the joint index
of each active joint. The following example picks the active joints out of a forward kinematics
result to build a command.

```cpp
const ah2::HandDescription& description = ah2::get_description(config.hand_model);
std::vector<double> joints;
ah2::fk_actuator_to_joint(config.hand_model, encoder, joints);

ah2::JointPositionCommand command(description);
for (std::size_t j = 0; j < description.active_joint_count; ++j) {
  command.target[j] = joints[description.active_joints[j]];
}
```

> [!IMPORTANT]
> When you put a forward kinematics result into the `target` field of a command, pick the entries
> through the `active_joints` field as in the example above. If you copy the first entries up to
> length `active_joint_count`, values from the finger after the thumb onward go to other joints, and
> the robot hand moves to a posture that you did not intend.

> [!TIP]
> The following example runs what this chapter describes.
>
> - [`13_kinematics.cpp`](../../cpp/examples/13_kinematics.cpp): converts a target to actuators and
>   back to joints and prints the round-trip deviation. It prints the same comparison made against
>   the first 16 entries of the forward kinematics result as well, which gives the difference between the joint index and the active
>   joint index as a number. The conversion half runs without a robot hand.

## 7. HandState

[`HandState`](07_cpp_api_reference/types_state.md#handstate) holds the robot hand values that
[`get_state()`](07_cpp_api_reference/hand.md#handget_state) fills in. Build it once outside the loop
from the [`HandDescription`](07_cpp_api_reference/types_description.md#handdescription) and pass it
to `get_state()` every cycle.

```cpp
ah2::HandState state(hand.get_description());   // made once, outside the loop

// every cycle
hand.get_state(state);
```

| Field | Description |
|---|---|
| `timestamp` | The time of the cycle that `get_state()` read |
| `actuators` | Position, velocity and current of each actuator |
| `joints` | Angle, velocity and estimated torque of each joint |
| `tactile` | Tactile sensor values |
| `commanded` | The command of this cycle and the value sent to the actuators |

The values that `get_state()` and
[`get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics) fill can come from different
cycles.

### 7.1 Actuators and joints

The `actuators` field ([`ActuatorState`](07_cpp_api_reference/types_state.md#actuatorstate)) holds
the measured values of each actuator, and the `joints` field
([`JointState`](07_cpp_api_reference/types_state.md#jointstate)) holds the actuator values carried
into joint space through the kinematics. The array order and the joint position figure are in
[1.2 Joints and actuators](01_specification.md#2-joints-and-actuators).

| Field | Unit | Length |
|---|---|---|
| `actuators.position_count` | encoder count | `actuator_count` |
| `actuators.velocity_rpm` | rpm | `actuator_count` |
| `actuators.current_mA` | mA | `actuator_count` |
| `joints.position_rad` | rad | `joint_count` |
| `joints.velocity_rad_s` | rad/s | `joint_count` |
| `joints.effort_Nm` | N·m | `joint_count` |

The `joints.effort_Nm` field is estimated from the actuator current, so it can differ from the real
joint torque, and it is NaN on the passive joint4.

### 7.2 TactileState

The `state.tactile` field ([`TactileState`](07_cpp_api_reference/types_state.md#tactilestate))
holds, for each taxel of the fingers and the palm, the raw value that the sensor sends
(`std::int32_t`, no unit).

You read the values one area at a time. Choose the area with a
[`TactileArea`](07_cpp_api_reference/types_description.md#enum-tactilearea) value (`Thumb`, `Index`,
`Middle`, `Ring`, `Baby` or `Palm`). The `tactile_areas` field of the `HandDescription` lists the
areas that the hand model has. The following example prints every area in the `tactile_areas` field
with its name.

```cpp
const ah2::HandDescription& description = hand.get_description();
ah2::HandState state(description);
hand.get_state(state);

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

The taxel number figure and how it maps to the indices inside each area are in
[1.3 Tactile sensors](01_specification.md#3-tactile-sensors).

To decide contact, call [`set_tactile_bias()`](07_cpp_api_reference/hand.md#handset_tactile_bias)
while nothing touches the robot hand, and from the next cycle decide by the value of the
`state.tactile` field (the difference from the bias).

```cpp
// Call this while nothing touches the robot hand
hand.set_tactile_bias();

// The bias applies from the next cycle, so read after one cycle
std::this_thread::sleep_for(std::chrono::milliseconds(10));
ah2::HandState state(hand.get_description());
hand.get_state(state);                                    // the tactile field holds the difference from the bias
const ah2::TactileState bias = hand.get_tactile_bias();   // the tactile bias that is set
```

- From the next cycle, the `state.tactile` field holds each taxel as its raw value minus the bias,
  and the result can be negative.
- The bias stays until you call
  [`reset_tactile_bias()`](07_cpp_api_reference/hand.md#handreset_tactile_bias), and it remains after
  `disconnect()` and `clear_fault()`.
- `set_tactile_bias()` and `reset_tactile_bias()` accept the request and return `true` in `Connected`
  and `Running`. In other states they reject the request and return `false`, and the bias that is set
  does not change.

> [!NOTE]
> Temperature and a long grasp move the tactile raw values, so call `set_tactile_bias()` again
> while nothing is in contact.

### 7.3 CommandedState

The `commanded` field ([`CommandedState`](07_cpp_api_reference/types_state.md#commandedstate))
holds the command in effect in this cycle and the value that the SDK converted from that command and
sent to the actuators.

| Field | Type | Description |
|---|---|---|
| `commanded.command_mode` | [`CommandMode`](07_cpp_api_reference/types_command.md#enum-commandmode) | The kind of the command in effect in this cycle |
| `commanded.target` | `std::vector<double>` | The `target` of the command in effect in this cycle |
| `commanded.setpoint_mode` | [`SetpointMode`](07_cpp_api_reference/types_state.md#enum-setpointmode) | The kind of the `setpoint` value |
| `commanded.setpoint` | `std::vector<double>` | The value converted from the command and sent to the actuators. Length `actuator_count` |
| `commanded.source` | [`CommandSource`](07_cpp_api_reference/types_state.md#enum-commandsource) | What controlled the robot hand in this cycle |

- If the `source` field is `Command`, the command sent through `set_command()` was applied in this
  cycle. In any other cycle, the `target` and `setpoint` fields are NaN.
- The `setpoint` field is the value sent to the actuators, and the `setpoint_mode` field decides its
  unit.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/command/command_flow_dark.svg">
  <img src="../assets/command/command_flow.svg" alt="The controller that each command kind passes through and the value sent to the actuators">
</picture>

> [!TIP]
> The following examples run what this chapter describes.
>
> - [`14_read_state.cpp`](../../cpp/examples/14_read_state.cpp): prints the fields in turn to show
>   the `setpoint_mode` field being `None` before `run()` and `get_state()` and `get_diagnostics()`
>   reading their values separately.
> - [`15_tactile.cpp`](../../cpp/examples/15_tactile.cpp): takes the bias with `set_tactile_bias()`
>   while nothing is in contact, then prints the difference from it per finger and palm region. It
>   applies no torque.

## 8. Diagnostics

[`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics) gathers the state of the
robot hand and of the control and communication loop into one struct, and
[`get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics) fills it in.
Build a `Diagnostics` once, as with `HandState`, and pass it to `get_diagnostics()` on every read
([6.7 HandState](#7-handstate)).

```cpp
ah2::Diagnostics diagnostics(hand.get_description());   // made once, outside the loop

// every cycle
hand.get_diagnostics(diagnostics);
```

The `alert` field ([`Alert`](07_cpp_api_reference/types_diagnostics.md#enum-alert)) is the SDK's
summary of the other fields. If the `alert` field is not `None`, look for the cause in the fields
below.

While the control loop runs normally, each field holds the value in the Expected column. If a value
differs, see the section in the If not column.

| Field | Expected | If not |
|---|---|---|
| `alert` | `None` | The rows below |
| `lifecycle` | `Running` | If `Faulted`, [6.9.4 Recovering from Faulted](#94-recovering-from-faulted) |
| `homing_state` | `Succeeded` | [6.3 Homing](#3-homing) |
| `error_code` | `0` | The code of the event that made the hand `Faulted`. [13. Error messages and fixes](13_error_messages.md) |
| `actuator_health` | No `issue` and no error | [6.8.1 Actuator errors](#81-actuator-errors) |
| `link_health` | Near 2 ms for actuator frames, 10 ms for tactile frames | [6.8.2 Communication loss](#82-communication-loss) |
| `loop_health` | `period_ms` near 2 ms | Below |
| `rejected_command_count` | Does not grow | [6.5.2.2 Rejected by value](#522-rejected-by-value) |

Check the state of the control loop through the `loop_health` field
([`LoopHealth`](07_cpp_api_reference/types_diagnostics.md#loophealth)).

| Field | Description |
|---|---|
| `loop_health.cycles` | The cumulative cycles of the control loop |
| `loop_health.deadline_misses` | The cumulative cycles whose compute time exceeded the target period (2 ms) |
| `loop_health.period_ms` | The average interval between cycle starts over the last second |
| `loop_health.compute_ms` | The compute time of the last cycle |

### 8.1 Actuator errors

The `actuator_health` field holds an
[`ActuatorHealth`](07_cpp_api_reference/types_diagnostics.md#actuatorhealth) for each actuator, and
its length is `actuator_count`.

| Field | Description |
|---|---|
| `enabled` | Whether the actuator is in Operation Enabled. `false` is normal outside `Running` |
| `actuator_error_code` | The error that the actuator reports now ([`ActuatorErrorCode`](07_cpp_api_reference/types_diagnostics.md#enum-actuatorerrorcode)) |
| `issue` | The problem that the SDK recorded for that actuator ([`ActuatorIssue`](07_cpp_api_reference/types_diagnostics.md#enum-actuatorissue)) |

The following example prints the actuators that have a problem.

```cpp
const ah2::HandDescription& description = hand.get_description();
ah2::Diagnostics diagnostics(description);
hand.get_diagnostics(diagnostics);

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

- The SDK leaves an actuator that reports an error or has not enabled out of the command. It sends
  the measured position as the position and `0` as the effort.
- The `actuator_safety_policy` field decides when the hand becomes `Faulted`
  ([6.1.2 HandConfig](#12-handconfig)).

[13.9.1 Actuator error codes](13_error_messages.md#91-actuator-error-codes) lists the values and
codes, and [13.9.2 Actuator issues](13_error_messages.md#92-actuator-issues) covers when the SDK records
an `issue`.

### 8.2 Communication loss

When a frame is lost, the SDK does the following.

- If the actuator frames do not arrive for 100 ms, the hand becomes `Faulted` and the SDK
  sends nothing, so the actuators may hold the last command.
- If the tactile frames are lost, the SDK writes a warning log. If the `tactile_safety_policy` field
  is `StrictSafe` and the hand is `Running`, the hand becomes `Faulted`.
- `Faulted` stays even after communication comes back, so call
  [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault)
  ([6.9.4 Recovering from Faulted](#94-recovering-from-faulted)).
- The `link_health` field holds the arrival interval of each frame. When normal, it is near 2 ms for
  the actuator frames and near 10 ms for the tactile frames.

### 8.3 Diagnostic record

The SDK writes the `Diagnostics` at the moment the hand becomes `Faulted` and at an E3xx or higher
failure to the log file as a table ([8.5 Log record](08_cpp_logging.md#5-log-record)).

> [!TIP]
> The following example runs what this chapter describes.
>
> - [`16_diagnostics.cpp`](../../cpp/examples/16_diagnostics.cpp): a monitor that only reads and
>   prints the diagnostic values. It refreshes the `alert` and `loop_health` fields and the `issue`
>   and error code of each actuator. It applies no torque, so you can run it alongside another program.

## 9. Error handling

If an SDK call cannot finish the action that it requested, the SDK throws an exception or returns
`false`. The figure below shows how an error that starts at a call from the application or at a fault
on the robot hand or the CAN bus reaches the application as an exception, the `lifecycle` and the log.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/error_handling/error_handling_dark.svg">
  <img src="../assets/error_handling/error_handling.svg" alt="How the exception, the lifecycle and the log reach the application from the two places an error starts">
</picture>

Tell apart these 3, which have similar names.

- Call failure: reported by an exception or a `false` return
  ([6.9.1 Exceptions and rejections](#91-exceptions-and-rejections))
- `Faulted`: observed through the `lifecycle` value
  ([6.9.4 Recovering from Faulted](#94-recovering-from-faulted))
- Actuator error: observed through the `actuator_health` field
  ([6.8.1 Actuator errors](#81-actuator-errors))

### 9.1 Exceptions and rejections

A function reports a failure in one of 2 ways.

- [`set_command()`](07_cpp_api_reference/hand.md#handset_command),
  [`set_max_effort()`](07_cpp_api_reference/hand.md#handset_max_effort),
  [`set_controller_config()`](07_cpp_api_reference/hand.md#handset_controller_config),
  [`set_tactile_bias()`](07_cpp_api_reference/hand.md#handset_tactile_bias) and
  [`reset_tactile_bias()`](07_cpp_api_reference/hand.md#handreset_tactile_bias): on a rejection they
  return `false`. The previous command, settings and bias stay in effect, and the SDK
  log records the reason.
- Every other function: on failure it throws
  [`Exception`](07_cpp_api_reference/types_error.md#exception--stdruntime_error). The state transition
  functions, the query functions whose names start with `get_`, and the functions of `HandManager`
  belong here.

`Exception` inherits from `std::runtime_error` and carries an error code. Its `what()` is the message with the side of the
robot hand and the error code in front.

The following example reads the code and the reason from an exception.

```cpp
try {
  hand.run();
} catch (const ah2::Exception& error) {
  const std::uint16_t code = error.code();          // the error code, 202 for E202
  const char* reason       = error.what();          // "[right] [E202] cannot run hand: not connected"
  const bool reconnect     = ah2::can_reconnect(error); // whether reconnecting may fix this failure

  // the application decides what to do with the code, the reason and the reconnect flag.
  // 9.3 Recovery patterns has the structures
}
```

- Code: [13. Error messages and fixes](13_error_messages.md) gives the cause and fix. Compare
  against the constants in [`error_code`](07_cpp_api_reference/types_error.md#namespace-error_code).
- Reconnect: if [`can_reconnect()`](07_cpp_api_reference/types_error.md#can_reconnect) returns
  `true`, reconnect after you resolve the cause. If it returns `false`, check the cause and run the
  program again.
- Log: write `what()` to the application log in the catch block.
- Recovery: decide the next step with
  [`get_lifecycle()`](07_cpp_api_reference/hand.md#handget_lifecycle). If it returns `Faulted`, follow
  [6.9.4 Recovering from Faulted](#94-recovering-from-faulted).

When a `set_*()` function or `reset_tactile_bias()` is rejected, the SDK writes a log line in the same
form as the `what()` of an exception. [8.5 Log record](08_cpp_logging.md#5-log-record) gives the rule
for logging a rejection that repeats.

```text
[left] [E205] cannot set command: not homed
[left] [E107] cannot set controller config: joint impedance stiffness must be finite and in [0, 1]
```

In `Faulted`, `set_command()` rejects the command with the code of the event that made the hand
`Faulted`, and the `error_code` field of
[`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics) holds the same code. When you get
`false`, pass the `error_code` field to `can_reconnect()` to decide whether to reconnect.

```cpp
if (!hand.set_command(command)) {
  hand.get_diagnostics(diagnostics);
  if (diagnostics.lifecycle == ah2::HandLifecycle::Faulted) {
    const bool reconnect = ah2::can_reconnect(diagnostics.error_code);   // whether reconnecting may fix this failure
  }
}
```

### 9.2 Detecting a failure

The path that detects a failure depends on the kind of failure.

- A failure of the function that you called: an exception or a `false` return.
  [6.2.3 Transition failure](#23-transition-failure) gives the lifecycle after a state transition
  function fails.
- A failure between calls (communication loss, the actuator error limit and so on): `get_lifecycle()`
  returns `Faulted`. [13.1.3 Calls refused in Faulted](13_error_messages.md#13-calls-refused-in-faulted)
  gives the code of each event.

A failure between calls does not show as an exception or a `false` return until the SDK rejects your
next call. In an application that sends a command every cycle, the first `set_command()` after the
hand becomes `Faulted` returns `false`.
[`get_lifecycle()`](07_cpp_api_reference/hand.md#handget_lifecycle),
[`get_state()`](07_cpp_api_reference/hand.md#handget_state) and
[`get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics) do not throw even in
`Faulted`, so read them periodically to monitor.

If another thread calls `stop()`, the hand moves from `Running` to `Connected` without an exception.
The structure in 9.3.1 checks the `lifecycle` value every cycle, so it also detects a `stop()` from
another thread and calls `run()` again on the next cycle.

### 9.3 Recovery patterns

The current lifecycle decides which stage your recovery starts from.

| Lifecycle | Resume from |
|---|---|
| `Faulted` | [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) ([6.9.4 Recovering from Faulted](#94-recovering-from-faulted)) |
| `Disconnected` | [`connect()`](07_cpp_api_reference/hand.md#handconnect) |
| `Connected` | [`run()`](07_cpp_api_reference/hand.md#handrun) |
| `Running` | Send a command right away |

A transition call stops the calling thread until the SDK confirms the transition. The Timeout column
of [6.2.2 State transition calls](#22-state-transition-calls) gives the maximum wait time.

Applications fall into 3 structures by who decides the lifecycle. In each of them, you catch
exceptions in one place, and you check the return value of `set_command()` where you call it.

- [Self-managed](#931-self-managed-lifecycle): the application loop holds `Running` every cycle.
  One catch inside the loop.
- [Externally managed](#932-externally-managed-lifecycle): outside requests decide `run`, `stop` and
  `disconnect`. Use it when the higher-level controller that sends the commands cannot tolerate a
  pause during recovery. One catch in the request handler.
- [Exit on failure](#933-exit-on-failure): calls in order and exits on failure. One catch that wraps
  the whole.

In the 3 examples, a name without the `ah2::` prefix marks a place that the application fills in,
and the declarations at the top of each example name the items that you need.

#### 9.3.1 Self-managed lifecycle

The self-managed structure checks the lifecycle every cycle, performs the remaining stage, and then
sends a command, and on the first cycle the same switch also performs the initial connection. The
following example continues to the next cycle only on a failure for which `can_reconnect()` returns
`true`, and ends the application loop on any other failure.

```cpp
#include <cstdint>
#include <cstdio>
#include <string>
#include <aidin_hand2/aidin_hand2.hpp>

namespace ah2 = aidin_hand2;

// ------------------------------ Application ---------------------------------
// how you build a command and how you keep the period differ per application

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
    // the stop and closes the connection, so you need not call stop() or disconnect()
    ah2::HandManager manager;
    ah2::Hand hand = manager.create(config);
    hand.set_max_effort(1000.0);   // this call ignores the lifecycle, so set it here

    // made once at the hand's lengths, and only its target is refilled every cycle
    ah2::JointPositionCommand command(hand.get_description());

    // read when set_command() is rejected, for the cause code of Faulted
    ah2::Diagnostics diagnostics(hand.get_description());

    // the last reason printed, so a failure that repeats every cycle prints one time
    std::string last_error;

    // clear Faulted only after seeing a failure that can be retried
    bool retry_allowed = false;

    // true for a failure worth another try. an actuator, call order or SDK internal failure fails
    // for the same reason every cycle, so a person must check it
    const auto worth_retrying = [&](std::uint16_t code, const std::string& text) {
      if (!ah2::can_reconnect(code)) {
        std::fprintf(stderr, "%s\n", text.c_str());
        return false;
      }
      // if you skip this cycle, the switch on the next cycle performs the remaining stages
      retry_allowed = true;
      if (last_error != text) std::fprintf(stderr, "%s\n", text.c_str());
      last_error = text;
      return true;
    };

    while (!shutdown_requested()) {
      try {
        switch (hand.get_lifecycle()) {
          case ah2::HandLifecycle::Faulted:
            if (!retry_allowed) break;   // when set_command() below is rejected, judge the cause code first
            hand.clear_fault();
            hand.run();
            break;
          case ah2::HandLifecycle::Disconnected: hand.connect(); [[fallthrough]];
          case ah2::HandLifecycle::Connected:    hand.run();     break;
          case ah2::HandLifecycle::Running:      break;
        }
        next_command(command);
        if (hand.set_command(command)) {
          retry_allowed = false;
          last_error.clear();
        } else {
          // in Faulted, error_code holds the cause code. the SDK log has the reason for the rejection
          hand.get_diagnostics(diagnostics);
          const std::string text = "set_command() rejected, error_code " + std::to_string(diagnostics.error_code);
          if (!worth_retrying(diagnostics.error_code, text)) return 1;
        }
      } catch (const ah2::Exception& error) {
        if (!worth_retrying(error.code(), error.what())) return 1;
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
- 2 kinds of failure during a run: the loop takes an exception of a state transition function through
  `code()` in the catch block and a rejection of `set_command()` through the `error_code` field, and
  `worth_retrying` judges both with `can_reconnect()`.
- The first cycle that sees `Faulted`: the loop does not call `clear_fault()` right away. When
  `set_command()` returns `false`, it first judges the cause code in the `error_code` field with
  `can_reconnect()`. On an actuator error the application loop ends, and on lost communication it
  starts from `clear_fault()` on the next cycle.

#### 9.3.2 Externally managed lifecycle

In the externally managed structure, the application loop does not call `run()` on its own, and
outside requests decide `run`, `stop` and `disconnect`.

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

    // when the manager leaves scope it destroys the hands that it owns and confirms the stop
    ah2::HandManager manager;
    ah2::Hand hand = manager.create(config);

    // made once at the hand's lengths, and only its target changes with each request
    ah2::JointPositionCommand command(hand.get_description());
    ah2::Diagnostics diagnostics(hand.get_description());

    while (!shutdown_requested()) {
      // the hand can become Faulted even while no request arrives, so keep publishing the state.
      // get_diagnostics() does not throw even in Faulted
      hand.get_diagnostics(diagnostics);
      send_state(diagnostics);

      if (auto request = poll_request(); request) {
        try {
          bool accepted = true;
          switch (request->kind) {
            case Kind::Connect:    hand.connect();                     break;
            case Kind::Disconnect: hand.disconnect();                  break;
            case Kind::Run:        hand.run();                         break;
            case Kind::Stop:       hand.stop();                        break;
            case Kind::Home:       hand.home();                        break;
            case Kind::ClearFault: hand.clear_fault();                 break;
            case Kind::Command:
              command.target = request->target;   // set_command() rejects a wrong length
              accepted = hand.set_command(command);
              break;
          }
          // the SDK log of this program has the reason for a rejection
          send_response(*request, accepted, accepted ? "" : "command rejected, see the SDK log");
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

A program that runs once and exits (a calibration that only homes, a replay of a fixed posture and
so on) wraps the whole program in one `try`. On failure, fix the cause and run the program again.

The following example calls everything in order, from the logging setup to the shutdown. The AIDIN
Hand Gen2 actually moves, so change the `target` and the effort bound to match your environment.
[8. C++ logging](08_cpp_logging.md) covers the log settings.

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

  // on the way out of main it destroys the hands that it owns and confirms the stop, so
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
    if (hand.set_command(command)) {
      std::this_thread::sleep_for(std::chrono::seconds(1));
    } else {
      exit_code = 1;                     // the SDK log has the reason for the rejection
    }
  } catch (const ah2::Exception& error) {
    std::fprintf(stderr, "%s\n", error.what());   // also write the reason to the console
    exit_code = 1;
  }

  ah2::flush_log();
  return exit_code;
}
```

### 9.4 Recovering from Faulted

In `Faulted`, the only state transition functions you can call are
[`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) and
[`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect). To control the robot hand again,
follow these steps.

1. Check the cause that made the hand `Faulted` through the `error_code` field, and resolve it with
   the fix in [13. Error messages and fixes](13_error_messages.md).
2. Call `clear_fault()`. On success the hand is `Connected`.
3. Call `run()`. If the `auto_home` field is `false`, you must also call
   [`home()`](07_cpp_api_reference/hand.md#handhome) before the SDK accepts a command other than `Idle`.

```cpp
hand.clear_fault();   // Connected on success
hand.run();           // homing finishes here as well when auto_home=true
```

- If `clear_fault()` called in `Faulted` fails, the failed code becomes the new `error_code` and the
  hand stays `Faulted`. The command is `Idle`, and the `homing_state` field is also `NotRun` unless
  the failure is an E3xx. Resolve the cause and call `clear_fault()` again.
- The SDK does not clear `Faulted` on its own. To retry automatically, the application passes the
  `error_code` field to `can_reconnect()` to judge the failure and calls `clear_fault()`, as in 9.3.1.
- The `max_effort` value, the controller settings, and the tactile bias stay as they are.

`clear_fault()` called in `Connected` keeps the connection and clears only the actuator errors, and
does not change `homing_state`. Use this call to clear the actuator errors when the SDK rejects
`run()` with E502.

### 9.5 When the program ends

When the `HandManager` leaves scope, or when you call
[`destroy()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy) or
[`destroy_all()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy_all), the SDK confirms the
stop and then closes the connection.
[`~HandManager()`](07_cpp_api_reference/hand_manager.md#handmanagerhandmanager-1) gives what happens
when the program ends through `exit()` or an uncaught exception without destroying the hand.

If the application receives a termination, suspension or crash signal for which it has not installed
a handler, the SDK sends a stop to the hands in `Running` and then lets the default action of
the signal take place. [`connect()`](07_cpp_api_reference/hand.md#handconnect) gives the behavior per
signal.

If the application has installed a handler, make the handler only record the shutdown request, and
let the `HandManager` be destroyed after the application loop ends.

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
> In the following cases the SDK cannot send a stop, and the actuators may hold the last
> command. To stop the robot hand then, you must cut the power of the robot hand.
>
> - The program receives `SIGKILL` or `SIGSTOP`, or ends with `_exit()`
> - A debugger pauses the program
> - A crash occurs inside the thread of the control loop
> - The PC loses power, or the CAN cable or adapter is disconnected

> [!TIP]
> The following examples run what this chapter describes. Examples `18`, `19` and `20` each mirror
> one of the 3 structures of 9.3.
>
> - [`17_fault_recovery.cpp`](../../cpp/examples/17_fault_recovery.cpp): when `set_command()` returns
>   `false` in the command loop, judges the failure with the `error_code` field and `can_reconnect()`,
>   recovers with `clear_fault()`, and sends the command again. The wait before each new try grows from
>   1 s up to 10 s.
> - [`18_self_managed.cpp`](../../cpp/examples/18_self_managed.cpp): the structure of 9.3.1. The
>   first cycle performs the initial connect.
> - [`19_external_server.cpp`](../../cpp/examples/19_external_server.cpp) ·
>   [`19_external_client.cpp`](../../cpp/examples/19_external_client.cpp): the structure of 9.3.2.
>   Start the server first.
> - [`20_exit_on_failure.cpp`](../../cpp/examples/20_exit_on_failure.cpp): the structure of 9.3.3.
>   It declares [`HandManager`](07_cpp_api_reference/hand_manager.md#handmanager) outside the `try`.
