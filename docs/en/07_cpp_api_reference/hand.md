[← C++ API Reference](../07_cpp_api_reference.md) | English | [한국어](../../ko/07_cpp_api_reference/hand.md)

# `hand/hand.hpp`

| Symbol | Kind | Description |
|---|---|---|
| [`Hand`](#hand-class) | class | A handle that points at one `HandCore` object |

---

## `Hand` class

The [`HandManager::create()`](hand_manager.md#handmanagercreate) function returns a `Hand` object, and you destroy the `HandCore`
object that the `Hand` object points at with the [`HandManager::destroy()`](hand_manager.md#handmanagerdestroy) function. You cannot copy a
`Hand` object, you can only move it, and you can call the member functions of the `Hand` class from several threads.

When a function fails, it throws an exception of the [`Exception`](types_error.md#exception-class) class. The `set_*()` functions and the
[`reset_tactile_bias()`](#handreset_tactile_bias) function return `false` when they reject a request. The states in which you can call each
state transition function are in [6.2.2 State transition calls](../06_cpp_usage_guide.md#22-state-transition-calls).

| Group | Member | Description |
|---|---|---|
| Connection | [`connect()`](#handconnect) | Connects to CAN and starts receiving data |
| | [`disconnect()`](#handdisconnect) | In the `Running` state, confirms the stop and then disconnects |
| Operation | [`run()`](#handrun) | Confirms that the actuators are enabled and starts the control |
| | [`stop()`](#handstop) | Confirms the actuator stop and changes the lifecycle to `Connected` |
| | [`home()`](#handhome) | Runs homing and waits until it finishes |
| | [`clear_fault()`](#handclear_fault) | Clears the actuator errors and changes the lifecycle to `Connected` |
| Command | [`set_command()`](#handset_command) | Passes a command and selects the controller |
| | [`get_command_mode()`](#handget_command_mode) | The `CommandMode` value of the last command that was set |
| Settings | [`set_max_effort()`](#handset_max_effort) | Sets the max effort |
| | [`get_max_effort()`](#handget_max_effort) | The max effort in use |
| | [`set_controller_config()`](#handset_controller_config) | The settings of the joint position controller or the joint impedance controller |
| | [`get_joint_position_config()`](#handget_joint_position_config) | The joint position controller settings in use |
| | [`get_joint_impedance_config()`](#handget_joint_impedance_config) | The joint impedance controller settings in use |
| | [`set_workspace_clamp()`](#handset_workspace_clamp) | Sets the workspace clamp method |
| | [`get_workspace_clamp()`](#handget_workspace_clamp) | The workspace clamp method in use |
| Tactile | [`set_tactile_bias()`](#handset_tactile_bias) | Sets the tactile raw values of the next cycle as the bias |
| | [`reset_tactile_bias()`](#handreset_tactile_bias) | Resets the tactile bias to `0` |
| | [`get_tactile_bias()`](#handget_tactile_bias) | The tactile bias that was set |
| Query | [`get_lifecycle()`](#handget_lifecycle) | The current lifecycle |
| | [`get_state()`](#handget_state) | The latest state of the actuators, joints, tactile sensors and command |
| | [`get_diagnostics()`](#handget_diagnostics) | The latest state of the robot hand and the control and communication loop |
| | [`get_hand_info()`](#handget_hand_info) | The information that the robot hand reported at connection |
| | [`get_description()`](#handget_description) | The array lengths, names and orders of the robot hand model |

---

### `Hand::connect()`

```cpp
void connect();
```

Connects to CAN and waits up to 10 s until the SDK has received all the data of the robot hand that the
[`connection_mode`](types_config.md#handconfig-struct) field value requires. The `connect()` function does not enable the actuators. If another
thread calls the `disconnect()` function or destroys the `HandCore` object while the function waits, the `connect()` function returns without an
exception, and the lifecycle is `Disconnected`.

**Throws**         ｜ E111 · E201 · E207 · E3xx · E401 · E601<br>
**Preconditions**  ｜ `Disconnected` · `Connected` (returns immediately)<br>
**Postconditions** ｜ `Connected`<br>
**Notes**          ｜ The SDK installs a signal handler for each signal in the following table that the application has not
installed a handler for and has not blocked. The signal handler of the SDK sends a stop to the robot hand in the `Running` state, prints the line
`[aidin_hand2] stop sent before the signal acts` to `stderr`, and then runs the default action of the signal

| Signal | Default action |
|---|---|
| `SIGHUP` `SIGINT` `SIGQUIT` `SIGPIPE` `SIGTERM` `SIGABRT` `SIGBUS` `SIGFPE` `SIGILL` `SIGSEGV` | Program ends |
| `SIGTSTP` (`Ctrl-Z`) `SIGTTIN` `SIGTTOU` | Program stops<br>After it resumes with `SIGCONT`: the `Connected` state |

---

### `Hand::disconnect()`

```cpp
void disconnect();
```

In the `Running` state, confirms the actuator stop of the same target as the [`stop()`](#handstop) function for up to 1 s and then
closes the CAN connection. The SDK deletes the last command and replaces it with [`Idle`](types_command.md#idle-struct).

**Throws**         ｜ E207 · E307 · E402 · E505<br>
**Preconditions**  ｜ `Disconnected` (returns immediately) · `Connected` · `Running` · `Faulted`<br>
**Postconditions** ｜ `Disconnected`<br>
**Notes**          ｜ Even when the SDK cannot confirm the stop, it closes the connection and then throws the exception

---

### `Hand::run()`

```cpp
void run();
```

Enables the actuators and starts the control. When the [`auto_home`](types_config.md#handconfig-struct) field is `true` and the
[`homing_state`](types_state.md#homingstate-enum) field is not `Succeeded`, the function first runs the same homing as the
[`home()`](#handhome) function.

- Success: it succeeds when all the actuators other than those specified in the [`disabled_actuators`](types_config.md#handconfig-struct)
  field and those that reported an error are enabled within 4 s. Until you pass the first command, the robot hand holds the
  position measured at the moment of enabling.
- Start check: in the following cases the function throws an exception at once, without changing the state.
  - The `tactile_safety_policy` field value is `Safe` or `StrictSafe` and the `receive_status` field of the tactile data is `Lost`
  - An actuator has the `NoResponse` value in the `issue` field of the `actuator_health` field
  - An actuator has an actuator error that the `actuator_safety_policy` field value does not allow
- Failure: the lifecycle is `Connected` and the command is `Idle`. When the SDK cannot confirm the stop, the lifecycle changes to `Faulted`.
- Interruption: if another thread calls the `stop()` or `disconnect()` function or destroys the `HandCore` object while the function waits, the SDK
  confirms the stop and the function returns without an exception. The lifecycle after the return is `Connected` for a `stop()` call and `Disconnected`
  for a `disconnect()` call or a destruction. When the SDK cannot confirm the stop, the lifecycle changes to `Faulted` and the function throws an exception.

**Throws**         ｜ E104 · E202 · E207 · E307 · E402 · E403 · E501 · E502 · E503 · E504 (when `auto_home` is `true`) · E505<br>
**Preconditions**  ｜ `Connected` · `Running` (returns immediately)<br>
**Postconditions** ｜ `Running`

---

### `Hand::stop()`

```cpp
void stop();
```

Sends a stop to the actuators, confirms the stop of all the actuators other than those specified in the
[`disabled_actuators`](types_config.md#handconfig-struct) field and those that reported an error, and then changes the lifecycle to `Connected`.
The SDK deletes the last command and replaces it with [`Idle`](types_command.md#idle-struct).

**Throws**         ｜ E202 · E207 · E307 · E402 · E505<br>
**Preconditions**  ｜ `Connected` (returns immediately) · `Running`<br>
**Postconditions** ｜ `Connected`<br>
**Notes**          ｜ When the SDK cannot confirm the stop within 1 s, the lifecycle changes to `Faulted`, and the actuators can keep the last command

---

### `Hand::home()`

```cpp
void home();
```

Runs homing and waits up to 22 s until it finishes (blocking).

- Start check: the same as the [`run()`](#handrun) function.
- Success: every actuator holds the encoder count `1000`.
- Failure: the `homing_state` field is `Failed`, the command is `Idle`, and the lifecycle is `Connected`.
- Interruption: the same as the `run()` function. The `homing_state` field is not `Succeeded`.

**Throws**         ｜ E104 · E202 · E207 · E307 · E402 · E403 · E501 · E502 · E504 · E505<br>
**Preconditions**  ｜ `Connected` · `Running`<br>
**Postconditions** ｜ `Running`, `homing_state` field value `Succeeded`<br>
**Notes**          ｜ The fingers move until the hard stop. The precautions and the time of each step are in [6.3 Homing](../06_cpp_usage_guide.md#3-homing)

---

### `Hand::clear_fault()`

```cpp
void clear_fault();
```

Clears the actuator errors and changes the lifecycle to `Connected`.

- Called in the `Faulted` state: reconnect (up to 10 s) → wait for the connection to settle (up to 2 s) → clear the actuator errors (up to 1 s) →
  `Connected`. The `homing_state` field becomes `NotRun` and the command becomes `Idle`.
- Called in the `Connected` state: wait for the connection to settle (only right after connecting, up to 2 s) → clear the actuator errors (up to 1 s). The connection
  stays, and the `homing_state` field does not change.
- Failure: the lifecycle from before the call stays. When you called the function in the `Faulted` state, the error code of the failure becomes the new `error_code` field value.
- Interruption: if another thread calls the `stop()` or `disconnect()` function or destroys the `HandCore` object while the function waits, the function returns
  without an exception. The lifecycle after the return is the lifecycle from before the call for a `stop()` call, and `Disconnected` for a `disconnect()` call or
  a destruction. When you called the function in the `Faulted` state, the `error_code` field does not change.

**Throws**         ｜ E111 · E202 · E206 · E207 · E3xx · E401 · E501 · E506 · E601<br>
**Preconditions**  ｜ `Connected` · `Faulted`<br>
**Postconditions** ｜ `Connected`<br>
**Notes**          ｜ When only the actuator errors that the `actuator_safety_policy` field value allows remain, the SDK writes a warning log and changes the lifecycle to
`Connected`. The recovery sequence is in [6.9.3 Faulted state](../06_cpp_usage_guide.md#93-faulted-state)

---

### `Hand::set_command()`

```cpp
bool set_command(const Idle& command) noexcept;
bool set_command(const JointPositionCommand& command) noexcept;
bool set_command(const JointImpedanceCommand& command) noexcept;
bool set_command(const ActuatorPositionCommand& command) noexcept;
bool set_command(const ActuatorEffortCommand& command) noexcept;
```

The type of the command struct decides which controller processes the command. From the next cycle, the command that you passed controls the robot hand, and
the command stays until the next `set_command()` call returns `true`. The SDK projects the `target` field of a joint command into the workspace
([12. Joint limits](../12_workspace_limits.md)). The conditions that check the length and the values are in
[the validation of the `types/command.hpp` header](types_command.md#validation).

**Parameters**     ｜ `command`: one of the 5 command structs<br>
**Returns**        ｜ `true` when the function accepts the command, `false` when it rejects it. The error codes of a rejection are E109 (except for `Idle`) · E112 (except for `Idle`) ·
E202 · E204 · E205 · E207 · E901 · the error code of the cause that changed the lifecycle to `Faulted`<br>
**Preconditions**  ｜ The `Running` state and the `homing_state` field value `Succeeded`<br>
**Notes**          ｜ When the function rejects a command, the SDK keeps sending the last command and writes the reason for the rejection to the log

---

### `Hand::get_command_mode()`

```cpp
[[nodiscard]] CommandMode get_command_mode() const;
```

Returns the `CommandMode` value of the last command that was set. Both the commands that you passed to the `set_command()` function and the commands that the SDK set
(holding the position after the `run()` function, `Idle` after the `stop()` function, and so on) count.

**Returns**        ｜ A [`CommandMode`](types_command.md#commandmode-enum) value<br>
**Throws**         ｜ E207

---

### `Hand::set_max_effort()`

```cpp
bool set_max_effort(double limit) noexcept;
bool set_max_effort(const std::vector<double>& limit) noexcept;
```

Sets the max effort (the upper limit of the actuator effort). When you pass a `double` value, the SDK applies the same value to all the actuators, and when you pass a
vector, it applies a different value to each actuator.

**Parameters**     ｜ `limit`: the unit is 0.1% of the rated current. A value outside 0~2000 is limited to `0` or `2000` and then applied. The length of the vector is the
[`actuator_count`](types_description.md#handdescription-struct) field value<br>
**Returns**        ｜ `true` when the function accepts the request, `false` when it rejects it. The error codes of a rejection are E105 (a NaN or Inf is present) ·
E109 (the length of the vector differs from the `actuator_count` field value) · E207 · E901<br>
**Notes**          ｜ When the function rejects a request, the SDK writes the reason for the rejection to the log. You can call it regardless of the lifecycle, and the value that you set
stays after the [`clear_fault()`](#handclear_fault) and [`disconnect()`](#handdisconnect) functions

---

### `Hand::get_max_effort()`

```cpp
[[nodiscard]] std::vector<double> get_max_effort() const;
```

Returns the max effort in use.

**Returns**        ｜ The max effort of each actuator (0.1% of the rated current), with the length [`actuator_count`](types_description.md#handdescription-struct).
All `1000` when you have not set it<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ You can call it regardless of the lifecycle

---

### `Hand::set_controller_config()`

```cpp
bool set_controller_config(const JointPositionConfig& config) noexcept;
bool set_controller_config(const JointImpedanceConfig& config) noexcept;
```

Changes the settings of the joint position controller or the joint impedance controller. The SDK applies the changed settings from the next cycle.

**Parameters**     ｜ `config`: a [`JointPositionConfig`](types_config.md#jointpositionconfig-struct) or
[`JointImpedanceConfig`](types_config.md#jointimpedanceconfig-struct) struct<br>
**Returns**        ｜ `true` when the function accepts the request, `false` when it rejects it. The error codes of a rejection are E106 · E107 · E108 (a field value is NaN or Inf, or outside the allowed range) ·
E109 (the length of `stiffness` differs from the [`active_joint_count`](types_description.md#handdescription-struct)
field value) · E207 · E901<br>
**Notes**          ｜ You can call it regardless of the lifecycle, and when the function rejects a request, the SDK writes the reason for the rejection to the log. The settings of the controller that you did not
pass do not change

---

### `Hand::get_joint_position_config()`

```cpp
[[nodiscard]] JointPositionConfig get_joint_position_config() const;
```

Returns the joint position controller settings in use.

**Returns**        ｜ A [`JointPositionConfig`](types_config.md#jointpositionconfig-struct) struct. The defaults when you have not set it<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ You can call it regardless of the lifecycle

---

### `Hand::get_joint_impedance_config()`

```cpp
[[nodiscard]] JointImpedanceConfig get_joint_impedance_config() const;
```

Returns the joint impedance controller settings in use.

**Returns**        ｜ A [`JointImpedanceConfig`](types_config.md#jointimpedanceconfig-struct) struct. The defaults when you have not set it<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ You can call it regardless of the lifecycle

---

### `Hand::set_workspace_clamp()`

```cpp
bool set_workspace_clamp(WorkspaceClamp mode) noexcept;
```

Sets how the [`set_command()`](#handset_command) function projects the `target` field of a joint command into the workspace.
The SDK applies the changed method from the next `set_command()` call, and it does not project the `target` field of a command that you already passed again.

**Parameters**     ｜ `mode`: a [`WorkspaceClamp`](types_config.md#workspaceclamp-enum) value<br>
**Returns**        ｜ `true` when the function accepts the request, `false` when it rejects it. The error codes of a rejection are E113 (a value that `WorkspaceClamp` does not define) · E207 · E901<br>
**Notes**          ｜ You can call it regardless of the lifecycle, and the method that you set stays after the [`clear_fault()`](#handclear_fault) and
[`disconnect()`](#handdisconnect) functions. The range model is in [12. Joint limits](../12_workspace_limits.md)

---

### `Hand::get_workspace_clamp()`

```cpp
[[nodiscard]] WorkspaceClamp get_workspace_clamp() const;
```

Returns the workspace clamp method in use.

**Returns**        ｜ A [`WorkspaceClamp`](types_config.md#workspaceclamp-enum) value. `Nearest` when you have not set it<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ You can call it regardless of the lifecycle

---

### `Hand::set_tactile_bias()`

```cpp
bool set_tactile_bias() noexcept;
```

Requests setting the tactile bias and returns at once. The raw values of the next cycle become the bias, and from the cycle in which the bias is set, the `tactile` field of the
[`HandState`](types_state.md#handstate-struct) struct holds the raw value minus the bias (it can be negative). The SDK writes the line
`tactile bias set` to the log in the cycle in which the bias is set.

**Returns**        ｜ `true` when the function accepts the request, `false` when it rejects it. The error codes of a rejection are E202 · E207 · E901 · the error code of the cause that changed the lifecycle to
`Faulted`<br>
**Preconditions**  ｜ `Connected` · `Running`<br>
**Notes**          ｜ Call it while nothing touches the robot hand. When the function rejects a request, the SDK writes the reason for the rejection to the log, and the bias that you set
stays after the [`clear_fault()`](#handclear_fault) and [`disconnect()`](#handdisconnect) functions until you call the
[`reset_tactile_bias()`](#handreset_tactile_bias) function

---

### `Hand::reset_tactile_bias()`

```cpp
bool reset_tactile_bias() noexcept;
```

Requests resetting the tactile bias to `0` and returns at once. From the next cycle, the `tactile` field of the
[`HandState`](types_state.md#handstate-struct) struct holds the raw values, and the SDK writes the line `tactile bias reset` to the log.

**Returns**        ｜ `true` when the function accepts the request, `false` when it rejects it. The error codes of a rejection are E202 · E207 · E901 · the error code of the cause that changed the lifecycle to
`Faulted`<br>
**Preconditions**  ｜ `Connected` · `Running`<br>
**Notes**          ｜ When the function rejects a request, the SDK writes the reason for the rejection to the log

---

### `Hand::get_tactile_bias()`

```cpp
[[nodiscard]] TactileState get_tactile_bias() const;
```

Returns the tactile bias that you set with the [`set_tactile_bias()`](#handset_tactile_bias) function.

**Returns**        ｜ A [`TactileState`](types_state.md#tactilestate-class) object. All `0` when you have not set it or after you call `reset_tactile_bias()`<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ You can call it regardless of the lifecycle

---

### `Hand::get_lifecycle()`

```cpp
[[nodiscard]] HandLifecycle get_lifecycle() const;
```

Returns the current lifecycle. It is the same value as the `lifecycle` field of the `Diagnostics` struct that you read with the
[`get_diagnostics()`](#handget_diagnostics) function.

**Returns**        ｜ A [`HandLifecycle`](types_state.md#handlifecycle-enum) value<br>
**Throws**         ｜ E207

---

### `Hand::get_state()`

```cpp
void get_state(HandState& out) const;
```

Writes the latest state of the actuators, joints, tactile sensors and command into the `out` argument. For the `out` argument, pass a `HandState` object that you created as in
`HandState state(hand.get_description());`.

**Parameters**     ｜ `out`: the [`HandState`](types_state.md#handstate-struct) object to write the values into<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ All the values that one call reads are from the same cycle, and they can be from a different cycle than the values that you read with the `get_diagnostics()` function.
In the `Faulted` state, the values are fixed at those of the cycle in which the control and communication loop stopped

---

### `Hand::get_diagnostics()`

```cpp
void get_diagnostics(Diagnostics& out) const;
```

Writes the latest state of the robot hand and the control and communication loop into the `out` argument. For the `out` argument, pass a `Diagnostics` object that you created as in
`Diagnostics diagnostics(hand.get_description());`.

**Parameters**     ｜ `out`: the [`Diagnostics`](types_diagnostics.md#diagnostics-struct) object to write the values into<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ The `lifecycle`, `error_code`, `homing_state` and `rejected_command_count` fields and the `issue` field of the `actuator_health` field
are the values at the moment of the call, and the other fields are the values of the last cycle

---

### `Hand::get_hand_info()`

```cpp
[[nodiscard]] HandInfo get_hand_info() const;
```

Returns the information that the robot hand reported at connection.

**Returns**        ｜ A [`HandInfo`](types_description.md#handinfo-struct) struct<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ The current robot hand does not report this information, so every field of the `HandInfo` struct is empty

---

### `Hand::get_description()`

```cpp
[[nodiscard]] const HandDescription& get_description() const;
```

Returns the array lengths, names and orders of the robot hand model that you specified in the `hand_model` field of the
[`HandConfig`](types_config.md#handconfig-struct) struct. You can call it before you call the [`connect()`](#handconnect) function.

**Returns**        ｜ A reference to a [`HandDescription`](types_description.md#handdescription-struct) struct. Valid until the program ends<br>
**Throws**         ｜ None<br>
**Notes**          ｜ The function returns the same value after you destroy the `HandCore` object
