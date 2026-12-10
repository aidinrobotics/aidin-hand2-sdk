[← C++ API Reference](../07_cpp_api_reference.md) | English | [한국어](../../ko/07_cpp_api_reference/hand.md)

# `hand/hand.hpp`

| Symbol | Kind | Description |
|---|---|---|
| [`Hand`](#hand) | class | The handle that connects, controls and queries |

---

## `Hand`

Get one from [`HandManager::create()`](hand_manager.md#handmanagercreate) and destroy it with
[`HandManager::destroy()`](hand_manager.md#handmanagerdestroy). A `Hand` cannot be copied, only moved, and you
can call its methods from several threads.

A method throws [`Exception`](types_error.md#exception--stdruntime_error) on failure. The `set_*()` functions and
[`reset_tactile_bias()`](#handreset_tactile_bias) return `false` on a rejection. Which function each state
accepts is in [6.2.2 State transition calls](../06_cpp_usage_guide.md#22-state-transition-calls).

| Group | Member | Description |
|---|---|---|
| Connection | [`connect()`](#handconnect) | Connect to CAN and start receiving |
| | [`disconnect()`](#handdisconnect) | Stop the actuators when `Running`, then disconnect |
| | [`clear_fault()`](#handclear_fault) | Clear the actuator errors and return to `Connected` |
| Operation | [`run()`](#handrun) | Confirm the actuator enable and start control |
| | [`stop()`](#handstop) | Confirm the actuators' stop and return to `Connected` |
| | [`home()`](#handhome) | Home and wait until homing completes |
| Command | [`set_command()`](#handset_command) | Pass a command and select the controller |
| | [`get_command_mode()`](#handget_command_mode) | The mode of the last command received |
| Config | [`set_max_effort()`](#handset_max_effort) | Set the actuator current ceiling |
| | [`get_max_effort()`](#handget_max_effort) | The current ceiling in effect |
| | [`set_controller_config()`](#handset_controller_config) | Set the joint position filter or the joint impedance gains |
| | [`get_joint_position_config()`](#handget_joint_position_config) | The joint position controller settings in effect |
| | [`get_joint_impedance_config()`](#handget_joint_impedance_config) | The joint impedance controller settings in effect |
| Tactile | [`set_tactile_bias()`](#handset_tactile_bias) | Set the tactile raw values of the next cycle as the bias |
| | [`reset_tactile_bias()`](#handreset_tactile_bias) | Return the tactile bias to `0` |
| | [`get_tactile_bias()`](#handget_tactile_bias) | The tactile bias that is set |
| Observation | [`get_lifecycle()`](#handget_lifecycle) | The observed lifecycle |
| | [`get_state()`](#handget_state) | The values read from the robot hand |
| | [`get_diagnostics()`](#handget_diagnostics) | State of the communication, the control and communication loop, and the actuators |
| | [`get_hand_info()`](#handget_hand_info) | The information that the robot hand reported |
| | [`get_description()`](#handget_description) | The array lengths, names and orders that the model sets |

---

### `Hand::connect()`

```cpp
void connect();
```

Connects to CAN and waits up to 10 s until every frame of the robot hand that the
[`connection_mode`](types_config.md#handconfig) field sets arrives. It applies no torque.

**Throws**         ｜ E111 · E201 · E203 · E207 · E3xx · E401 · E601<br>
**Preconditions**  ｜ `Disconnected` · `Connected` (no-op)<br>
**Postconditions** ｜ `Connected`<br>
**Notes**          ｜ The SDK installs a handler for each signal below that the application has neither installed a
handler for nor blocked. The handler sends a stop to the hands in `Running`, writes the line
`[aidin_hand2] stop sent before the signal acts` to stderr, and then runs the default action of the signal

| Signal | After |
|---|---|
| `SIGHUP` `SIGINT` `SIGQUIT` `SIGPIPE` `SIGTERM` `SIGABRT` `SIGBUS` `SIGFPE` `SIGILL` `SIGSEGV` | The program ends |
| `SIGTSTP` (`Ctrl-Z`) `SIGTTIN` `SIGTTOU` | The program stops. When `SIGCONT` resumes it, the hand is `Connected` |

---

### `Hand::disconnect()`

```cpp
void disconnect();
```

When the hand is `Running`, confirms the actuators' stop (up to 1000 ms, the same actuators as [`stop()`](#handstop)),
then closes the CAN connection. It clears the previous command to [`Idle`](types_command.md#idle).

**Throws**         ｜ E207 · E402 · E505<br>
**Preconditions**  ｜ Any state. No-op in `Disconnected`<br>
**Postconditions** ｜ `Disconnected`<br>
**Notes**          ｜ If it cannot confirm the stop, it still disconnects and then throws

---

### `Hand::clear_fault()`

```cpp
void clear_fault();
```

Clears the actuator errors and returns to `Connected`.

- From `Faulted`: reconnects (up to 10 s), then clears the actuator errors (up to 1 s). The `homing_state` field
  becomes `NotRun` and the command becomes `Idle`
- From `Connected`: keeps the connection and clears only the actuator errors (up to 1 s). The `homing_state` field
  stays as it is
- On failure: stays in the state it was called from. From `Faulted`, the failed code becomes the cause

**Throws**         ｜ E111 · E202 · E203 · E206 · E207 · E3xx · E401 · E501 · E506 · E601<br>
**Preconditions**  ｜ `Connected` · `Faulted`<br>
**Postconditions** ｜ `Connected`<br>
**Notes**          ｜ If only errors that the actuator safety policy allows remain, it leaves a warning log and
returns to `Connected` without an exception. The recovery steps are in
[6.9.4 Recovering from Faulted](../06_cpp_usage_guide.md#94-recovering-from-faulted)

---

### `Hand::run()`

```cpp
void run();
```

Enables the actuators and starts control. With [`auto_home`](types_config.md#handconfig)`=true` and
[`homing_state`](types_state.md#enum-homingstate) other than `Succeeded`, it first homes the same way as
[`home()`](#handhome).

- Success: every actuator except the actuators in the [`disabled_actuators`](types_config.md#handconfig) field and
  the actuators that report an error is enabled (up to 4000 ms). Holds the measured position at the moment of the
  enable until the first command arrives
- Start checks: lost tactile frames (when the tactile safety policy is `Safe` or `StrictSafe`), actuators that sent
  no data, actuator errors that the actuator safety policy does not allow. If any is found, it rejects the call without
  changing anything
- On failure: the command is `Idle` and the lifecycle is `Connected`. `Faulted` if the SDK cannot confirm the stop

**Throws**         ｜ E104 · E202 · E203 · E207 · E402 · E403 · E501 · E502 · E503 · E504 (with `auto_home`) · E505<br>
**Preconditions**  ｜ `Connected` · `Running` (no-op)<br>
**Postconditions** ｜ `Running`

---

### `Hand::stop()`

```cpp
void stop();
```

Requests a stop, confirms that every actuator except the actuators in the
[`disabled_actuators`](types_config.md#handconfig) field and the actuators that report an error reached the stop
state, and returns to `Connected`. It clears the previous command to [`Idle`](types_command.md#idle).

**Throws**         ｜ E202 · E207 · E402 · E505<br>
**Preconditions**  ｜ `Connected` (no-op) · `Running`<br>
**Postconditions** ｜ `Connected`<br>
**Notes**          ｜ If it cannot confirm within 1000 ms, the hand becomes `Faulted` and the actuators may
still hold the last command

---

### `Hand::home()`

```cpp
void home();
```

Starts homing and waits until it ends.

- Start checks: the same as [`run()`](#handrun)
- Success: every actuator holds encoder count `1000`
- On failure: the `homing_state` field is `Failed`, the command is `Idle`, and the lifecycle is `Connected`

**Throws**         ｜ E104 · E202 · E203 · E207 · E402 · E403 · E501 · E502 · E504 · E505<br>
**Preconditions**  ｜ `Connected` · `Running`<br>
**Postconditions** ｜ `Running`, `homing_state = Succeeded`<br>
**Notes**          ｜ The fingers travel to their hard stops. The precautions are in
[6.3 Homing](../06_cpp_usage_guide.md#3-homing)

---

### `Hand::set_command()`

```cpp
bool set_command(const Idle& command) noexcept;
bool set_command(const JointPositionCommand& command) noexcept;
bool set_command(const JointImpedanceCommand& command) noexcept;
bool set_command(const ActuatorPositionCommand& command) noexcept;
bool set_command(const ActuatorEffortCommand& command) noexcept;
```

The argument type selects the controller. The SDK uses an accepted command from the next cycle, and the command
stays in effect until `set_command()` accepts the next command. The SDK projects a joint command into the joint
limits automatically ([12. Joint limits](../12_workspace_limits.md)). The length and value checks are in
[Validation](types_command.md#validation).

**Parameters**     ｜ `command`: one of the 5 commands<br>
**Returns**        ｜ `true` when the SDK accepts the command, `false` when it rejects it. The rejection codes are E109
(not for `Idle`) · E112 (not for `Idle`) · E202 · E204 · E205 (not for `Idle`) · E207 · E901 · the code of the event
that made the hand `Faulted`<br>
**Preconditions**  ｜ `Running` with `homing_state` at `Succeeded`. [`Idle`](types_command.md#idle) needs only `Running`<br>
**Notes**          ｜ On a rejection the previous command keeps going out and the SDK log records the reason. `true`
means that the SDK accepted the command, not that the fingers reached the target

---

### `Hand::get_command_mode()`

```cpp
[[nodiscard]] CommandMode get_command_mode() const;
```

Returns the mode of the last command received. This includes the commands that the SDK inserts (the position hold
after `run()`, the `Idle` that `stop()` sets, and others).

**Returns**        ｜ [`CommandMode`](types_command.md#enum-commandmode)<br>
**Throws**         ｜ E207

---

### `Hand::set_max_effort()`

```cpp
bool set_max_effort(double limit) noexcept;
bool set_max_effort(const std::vector<double>& limit) noexcept;
```

Sets the actuator current ceiling. The `double` overload sets one value for every actuator, and the vector overload
sets each actuator.

**Parameters**     ｜ `limit`: in 0.1% of rated current. The SDK clips values outside `[0, 2000]`. The vector holds
[`actuator_count`](types_description.md#handdescription) values<br>
**Returns**        ｜ `true` when accepted, `false` when rejected. The rejection codes are E105 (NaN or Inf) · E109
(the vector length is not `actuator_count`) · E207 · E901<br>
**Notes**          ｜ On a rejection the SDK keeps the previous ceiling and the SDK log records the reason. Callable
in any lifecycle state. The value remains after
[`clear_fault()`](#handclear_fault) and [`disconnect()`](#handdisconnect)

---

### `Hand::get_max_effort()`

```cpp
[[nodiscard]] std::vector<double> get_max_effort() const;
```

Returns the actuator current ceiling in effect.

**Returns**        ｜ The ceiling per actuator, [`actuator_count`](types_description.md#handdescription) values (in 0.1% of
rated current). All `1000` when never set<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ Callable in any lifecycle state

---

### `Hand::set_controller_config()`

```cpp
bool set_controller_config(const JointPositionConfig& config) noexcept;
bool set_controller_config(const JointImpedanceConfig& config) noexcept;
```

Sets the filter of the joint position controller or the gains of the joint impedance controller. The SDK applies
the settings from the next cycle.

**Parameters**     ｜ `config`: [`JointPositionConfig`](types_config.md#jointpositionconfig) or
[`JointImpedanceConfig`](types_config.md#jointimpedanceconfig)<br>
**Returns**        ｜ `true` when accepted, `false` when rejected. The rejection codes are E106 · E107 · E108 (a field
is non-finite or outside its allowed range) · E109 (the `stiffness` length is not
[`active_joint_count`](types_description.md#handdescription)) · E207 · E901<br>
**Notes**          ｜ Callable in any lifecycle state. On a rejection the SDK keeps the previous settings and the
SDK log records the reason. The settings of the type you did not pass stay unchanged

---

### `Hand::get_joint_position_config()`

```cpp
[[nodiscard]] JointPositionConfig get_joint_position_config() const;
```

Returns the joint position settings in effect.

**Returns**        ｜ [`JointPositionConfig`](types_config.md#jointpositionconfig). The defaults when never set<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ Callable in any lifecycle state

---

### `Hand::get_joint_impedance_config()`

```cpp
[[nodiscard]] JointImpedanceConfig get_joint_impedance_config() const;
```

Returns the joint impedance settings in effect.

**Returns**        ｜ [`JointImpedanceConfig`](types_config.md#jointimpedanceconfig). The defaults when never set<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ Callable in any lifecycle state

---

### `Hand::set_tactile_bias()`

```cpp
bool set_tactile_bias() noexcept;
```

Requests the tactile bias to be set and returns at once. The raw values of the next cycle become the bias, and from
that cycle the `tactile` field of [`HandState`](types_state.md#handstate) holds the raw value minus the bias (can be
negative). The log records the cycle that applied the bias as a `tactile bias set` line.

**Returns**        ｜ `true` when the SDK accepts the request, `false` when it rejects it. The rejection codes are
E202 · E207 · E901 · the code of the event that made the hand `Faulted`<br>
**Preconditions**  ｜ `Connected` · `Running`<br>
**Notes**          ｜ On a rejection the SDK leaves the bias unchanged and the SDK log records the reason. Call it
while nothing is in contact. The bias stays until [`reset_tactile_bias()`](#handreset_tactile_bias)
and remains after [`clear_fault()`](#handclear_fault) and [`disconnect()`](#handdisconnect)

---

### `Hand::reset_tactile_bias()`

```cpp
bool reset_tactile_bias() noexcept;
```

Requests the bias back to `0` and returns at once. From the next cycle, the `tactile` field of
[`HandState`](types_state.md#handstate) holds the raw values, and the log records a `tactile bias reset` line.

**Returns**        ｜ `true` when the SDK accepts the request, `false` when it rejects it. The rejection codes are
E202 · E207 · E901 · the code of the event that made the hand `Faulted`<br>
**Preconditions**  ｜ `Connected` · `Running`<br>
**Notes**          ｜ On a rejection the SDK leaves the bias unchanged and the SDK log records the reason

---

### `Hand::get_tactile_bias()`

```cpp
[[nodiscard]] TactileState get_tactile_bias() const;
```

Returns the tactile bias set with [`set_tactile_bias()`](#handset_tactile_bias).

**Returns**        ｜ [`TactileState`](types_state.md#tactilestate). All `0` when no bias is set or after a reset<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ Callable in any lifecycle state

---

### `Hand::get_lifecycle()`

```cpp
[[nodiscard]] HandLifecycle get_lifecycle() const;
```

Returns the lifecycle state that the hand actually reached. It is the same value as the `lifecycle` field of
[`get_diagnostics()`](#handget_diagnostics).

**Returns**        ｜ [`HandLifecycle`](types_state.md#enum-handlifecycle)<br>
**Throws**         ｜ E207

---

### `Hand::get_state()`

```cpp
void get_state(HandState& out) const;
```

Writes the latest values read from the robot hand into `out`. Make `out` as
`HandState state(hand.get_description());` and pass it.

**Parameters**     ｜ `out`: the [`HandState`](types_state.md#handstate) that receives the values<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ The values from one call all come from the same cycle, and they can come from a different cycle
than the values read with `get_diagnostics()`. In `Faulted`, they stay fixed at the values from when the control and
communication loop stopped

---

### `Hand::get_diagnostics()`

```cpp
void get_diagnostics(Diagnostics& out) const;
```

Writes the latest state of the communication, the control and communication loop, and the actuators into
`out`. Make `out` as `Diagnostics diagnostics(hand.get_description());` and pass it.

**Parameters**     ｜ `out`: the [`Diagnostics`](types_diagnostics.md#diagnostics) that receives the values<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ The `lifecycle`, `error_code`, `homing_state` and `rejected_command_count` fields and the `issue`
field of `actuator_health` are the values at the moment of the call, and the other fields come from the last cycle

---

### `Hand::get_hand_info()`

```cpp
[[nodiscard]] HandInfo get_hand_info() const;
```

Returns the information that the robot hand reported when it connected.

**Returns**        ｜ [`HandInfo`](types_description.md#handinfo)<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ This version of the robot hand reports no information, so every field is empty

---

### `Hand::get_description()`

```cpp
[[nodiscard]] const HandDescription& get_description() const;
```

Returns the array lengths, names and orders that the model of this hand sets. The `hand_model` field of
[`HandConfig`](types_config.md#handconfig) sets the model, so you can call it before [`connect()`](#handconnect).

**Returns**        ｜ A reference to [`HandDescription`](types_description.md#handdescription), valid until the program ends<br>
**Throws**         ｜ none<br>
**Notes**          ｜ Returns the same value on a destroyed handle
