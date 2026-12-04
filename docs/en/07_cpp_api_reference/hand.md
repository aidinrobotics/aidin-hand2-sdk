[← C++ API Reference](../07_cpp_api_reference.md) | English | [한국어](../../ko/07_cpp_api_reference/hand.md)

# `hand/hand.hpp`

| Symbol | Kind | Description |
|---|---|---|
| [`Hand`](#hand) | class | The handle that connects, controls and queries |

---

## `Hand`

Get one from [`HandManager::create()`](hand_manager.md#handmanagercreate) and destroy it with
[`HandManager::destroy()`](hand_manager.md#handmanagerdestroy).

- A `Hand` cannot be copied, only moved. Pass it to other functions by reference.
- Every method throws [`Exception`](types_error.md#exception--stdruntime_error) on failure. The cause and the
  fix for each code on a **Throws** line are in [Error messages](../13_error_messages.md).
- Every method except [`get_description()`](#handget_description) throws E207 when you call it on a destroyed
  handle.
- The states in which each state transition call is allowed are in
  [6.2.2 State transition calls](../06_cpp_usage_guide.md#22-state-transition-calls).
- In `Faulted`, only [`clear_fault()`](#handclear_fault) and [`disconnect()`](#handdisconnect) are allowed. The SDK
  rejects the other state transition calls and the command and tactile calls with the code of the event that
  caused `Faulted`.

| Group | Member | Description |
|---|---|---|
| Connection | [`connect()`](#handconnect) | Connect to CAN and start receiving |
| | [`disconnect()`](#handdisconnect) | Quick stop if needed, then disconnect |
| | [`clear_fault()`](#handclear_fault) | Clear the actuator errors and return to `Connected` |
| Operation | [`run()`](#handrun) | Confirm the actuator enable and start control |
| | [`stop()`](#handstop) | Confirm the actuator quick stop and return to `Connected` |
| | [`home()`](#handhome) | Home and wait until homing completes |
| Command | [`set_command()`](#handset_command) | Latch a command and select the controller |
| | [`get_command_mode()`](#handget_command_mode) | The mode of the last latched command |
| Config | [`set_max_effort()`](#handset_max_effort) | Actuator current ceiling |
| | [`get_max_effort()`](#handget_max_effort) | The current ceiling in effect |
| | [`set_controller_config()`](#handset_controller_config) | Joint position filter or joint impedance gains |
| | [`get_joint_position_config()`](#handget_joint_position_config) | The joint position settings in effect |
| | [`get_joint_impedance_config()`](#handget_joint_impedance_config) | The joint impedance settings in effect |
| Tactile | [`set_tactile_bias()`](#handset_tactile_bias) | Take the current tactile values as `0` |
| | [`reset_tactile_bias()`](#handreset_tactile_bias) | Return tactile to the raw values |
| | [`get_tactile_bias()`](#handget_tactile_bias) | The bias being subtracted |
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

Connects to CAN and waits for the frames of the robot hand. It sends nothing, so it applies no torque.

- Frames it waits for: every frame that [`connection_mode`](types_config.md#handconfig) uses. By default, 4 actuator
  frames and 8 tactile frames
- Wait: up to 10 s, with an info log every second
- First second after connecting: a [`run()`](#handrun), [`home()`](#handhome) or [`clear_fault()`](#handclear_fault)
  called in this second waits until the second has passed

**Throws**         ｜ E201 · E203 · E207 · E3xx · E401 · E601<br>
**Preconditions**  ｜ `Disconnected` · `Connected` (no-op)<br>
**Postconditions** ｜ `Connected`<br>
**Notes**          ｜ The SDK installs handlers for the signals that the application left at their default
action ([6.9.5 When the program ends](../06_cpp_usage_guide.md#95-when-the-program-ends))

---

### `Hand::disconnect()`

```cpp
void disconnect();
```

Confirms a quick stop if needed, then closes the CAN connection. It clears the previous command to
[`Idle`](types_command.md#idle).

- `Running`, or confirming a stop: confirm the quick stop (up to 1000 ms) → disconnect
- `Faulted`: disconnect without sending anything

**Throws**         ｜ E207 · E402 · E505<br>
**Preconditions**  ｜ Any state. No-op in `Disconnected`<br>
**Postconditions** ｜ `Disconnected`<br>
**Notes**          ｜ If it cannot confirm the quick stop, it still disconnects and then throws. A
[`run()`](#handrun), [`home()`](#handhome) or [`connect()`](#handconnect) waiting in another thread ends with E203

---

### `Hand::clear_fault()`

```cpp
void clear_fault();
```

Clears the actuator errors and returns to `Connected`. The steps depend on the state it is called from.

- From `Faulted`: close the connection → reconnect (up to 10 s) → clear `error_code` and `issue`, `homing_state`
  `NotRun`, command [`Idle`](types_command.md#idle) → wait 1 s → clear the actuator errors (up to 1 s) → `Connected`
- From `Connected`: clear `issue` → wait if within 1 s of connecting → clear the actuator errors (up to 1 s) →
  `Connected`
- On failure: `Connected` if called from `Connected`, and `Faulted` with the failed code as the cause if called
  from `Faulted`

**Throws**         ｜ E202 · E203 · E206 · E207 · E3xx · E401 · E501 · E506 · E601<br>
**Preconditions**  ｜ `Connected` · `Faulted`<br>
**Postconditions** ｜ `Connected`<br>
**Notes**          ｜ If only errors that the hand safety policy allows remain, it leaves a warning log and
succeeds. After it succeeds from `Faulted`, call [`run()`](#handrun) and [`home()`](#handhome)
again ([6.9.4 Recovering from Faulted](../06_cpp_usage_guide.md#94-recovering-from-faulted))

---

### `Hand::run()`

```cpp
void run();
```

Enables the actuators and starts control. With [`auto_home`](types_config.md#handconfig)`=true` and
[`homing_state`](types_state.md#enum-homingstate) other than `Succeeded`, it first homes the same way as
[`home()`](#handhome).

- Sequence: wait until 1 s after connecting → start checks → confirm the enable (up to 4000 ms) → `Running`
- Start checks: lost tactile frames (E403), actuators that sent no data (E501), actuator errors that the hand
  safety policy does not allow (E502). If any is found, it rejects the call without changing anything
- After it returns: holds the measured position at the moment of the enable until the first command arrives
- On failure: command `Idle` → confirm the quick stop → `Connected`. `Faulted` if the quick stop is not confirmed
  either (E402, E505)

**Throws**         ｜ E104 · E202 · E203 · E207 · E402 · E403 · E501 · E502 · E503 · E504 (with `auto_home`) · E505<br>
**Preconditions**  ｜ `Connected` · `Running` (no-op)<br>
**Postconditions** ｜ `Running`<br>
**Notes**          ｜ The SDK checks E403 only when the tactile safety policy is `Safe` or `StrictSafe`

---

### `Hand::stop()`

```cpp
void stop();
```

Requests a quick stop, confirms it, and returns to `Connected`. It clears the previous command to
[`Idle`](types_command.md#idle).

**Throws**         ｜ E202 · E207 · E402 · E505<br>
**Preconditions**  ｜ `Connected` (no-op) · `Running`<br>
**Postconditions** ｜ `Connected`<br>
**Notes**          ｜ If it cannot confirm within 1000 ms, the hand becomes `Faulted` and the actuators may
still hold the last command. A [`run()`](#handrun) or [`home()`](#handhome) waiting in another thread ends with E203

---

### `Hand::home()`

```cpp
void home();
```

Starts homing and waits until it ends. It enables the actuators internally, so there is no need to call
[`run()`](#handrun) first.

- Start checks: the same as `run()`. Every actuator not listed in [`disabled_actuators`](types_config.md#handconfig)
  must enable
- Success: every actuator holds encoder count `1000`
- On failure: `homing_state` `Failed` → command `Idle` → confirm the quick stop → `Connected`

**Throws**         ｜ E104 · E202 · E203 · E207 · E402 · E403 · E501 · E502 · E504 · E505<br>
**Preconditions**  ｜ `Connected` · `Running`<br>
**Postconditions** ｜ `Running`, `homing_state = Succeeded`<br>
**Notes**          ｜ The fingers travel to their hard stops. The precautions are in
[6.3 Homing](../06_cpp_usage_guide.md#3-homing)

---

### `Hand::set_command()`

```cpp
void set_command(const Idle& command);
void set_command(const JointPositionCommand& command);
void set_command(const JointImpedanceCommand& command);
void set_command(const ActuatorPositionCommand& command);
void set_command(const ActuatorEffortCommand& command);
```

The argument type selects the controller, and the command stays in effect until the next call.

- `target` length: [`active_joint_count`](types_description.md#handdescription) for a joint command and
  `actuator_count` for an actuator command. Another length throws E109 in any lifecycle state, and the SDK keeps
  the previous command
- Joint command: projected into the joint limits automatically ([Joint limits](../12_workspace_limits.md))
- Position command: the encoder count sent to an actuator never goes below `1000`
- Invalid value: the SDK rejects the command without an exception and keeps the previous command. The conditions
  are in [Validation](types_command.md#validation)

**Parameters**     ｜ `command`: one of the 5 commands<br>
**Throws**         ｜ E109 (not for `Idle`) · E202 · E204 · E205 (not for `Idle`) · E207<br>
**Preconditions**  ｜ `Running` with `homing_state` at `Succeeded`. [`Idle`](types_command.md#idle) needs only `Running`<br>
**Notes**          ｜ `Diagnostics::rejected_command_count` counts the commands rejected for invalid values. It does
not count a command refused with E109

---

### `Hand::get_command_mode()`

```cpp
[[nodiscard]] CommandMode get_command_mode() const;
```

Returns the mode of the last latched command. This includes the commands that the SDK inserts (the position hold
after `run()`, the `Idle` that `stop()` sets, and others).

**Returns**        ｜ [`CommandMode`](types_command.md#enum-commandmode)<br>
**Throws**         ｜ E207

---

### `Hand::set_max_effort()`

```cpp
void set_max_effort(double limit);
void set_max_effort(const std::vector<double>& limit);
```

Sets the actuator current ceiling. The `double` overload sets one value for every actuator, and the vector overload
sets each actuator.

**Parameters**     ｜ `limit`: in 0.1% of rated current. The SDK clips values outside `[0, 2000]`. The vector holds
[`actuator_count`](types_description.md#handdescription) values<br>
**Throws**         ｜ E105 (NaN or Inf) · E109 (the vector length is not `actuator_count`) · E207<br>
**Notes**          ｜ Callable in any lifecycle state. The value remains after [`clear_fault()`](#handclear_fault)
and [`disconnect()`](#handdisconnect)

---

### `Hand::get_max_effort()`

```cpp
[[nodiscard]] std::vector<double> get_max_effort() const;
```

Returns the actuator current ceiling that the control and communication loop uses from the next cycle on.

**Returns**        ｜ The ceiling per actuator, [`actuator_count`](types_description.md#handdescription) values (in 0.1% of
rated current). All `1000` when never set<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ Callable in any lifecycle state

---

### `Hand::set_controller_config()`

```cpp
void set_controller_config(const JointPositionConfig& config);
void set_controller_config(const JointImpedanceConfig& config);
```

Sets the filter of the joint position controller or the gains of the joint impedance controller. The SDK applies
the settings from the next cycle.

**Parameters**     ｜ `config`: [`JointPositionConfig`](types_config.md#jointpositionconfig) or
[`JointImpedanceConfig`](types_config.md#jointimpedanceconfig)<br>
**Throws**         ｜ E106 · E107 · E108 (a field is non-finite or outside its allowed range) · E109 (the `stiffness`
length is not [`active_joint_count`](types_description.md#handdescription)) · E207<br>
**Notes**          ｜ Callable in any lifecycle state. On failure the SDK keeps the previous settings, and the
settings of the type you did not pass stay unchanged

---

### `Hand::get_joint_position_config()`

```cpp
[[nodiscard]] JointPositionConfig get_joint_position_config() const;
```

Returns the joint position settings that the control and communication loop uses from the next cycle on.

**Returns**        ｜ [`JointPositionConfig`](types_config.md#jointpositionconfig). The defaults when never set<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ Callable in any lifecycle state

---

### `Hand::get_joint_impedance_config()`

```cpp
[[nodiscard]] JointImpedanceConfig get_joint_impedance_config() const;
```

Returns the joint impedance settings that the control and communication loop uses from the next cycle on.

**Returns**        ｜ [`JointImpedanceConfig`](types_config.md#jointimpedanceconfig). The defaults when never set<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ Callable in any lifecycle state

---

### `Hand::set_tactile_bias()`

```cpp
void set_tactile_bias();
```

Requests the current tactile values as the bias and returns at once.

- The raw values of the next cycle become the bias, and from that cycle the `tactile` field of
  [`HandState`](types_state.md#handstate) holds the raw value minus the bias (can be negative)
- The log records the cycle that applied the bias as a `tactile bias set` line

**Throws**         ｜ E202 · E207<br>
**Preconditions**  ｜ `Connected` · `Running`<br>
**Notes**          ｜ Call it while nothing is in contact. The bias stays until
[`reset_tactile_bias()`](#handreset_tactile_bias) and remains after [`clear_fault()`](#handclear_fault) and
[`disconnect()`](#handdisconnect)

---

### `Hand::reset_tactile_bias()`

```cpp
void reset_tactile_bias();
```

Requests the bias back to `0` and returns at once. From the next cycle, the `tactile` field of
[`HandState`](types_state.md#handstate) holds the raw values, and the log records a `tactile bias reset` line.

**Throws**         ｜ E202 · E207<br>
**Preconditions**  ｜ `Connected` · `Running`

---

### `Hand::get_tactile_bias()`

```cpp
[[nodiscard]] TactileState get_tactile_bias() const;
```

Returns the values that [`set_tactile_bias()`](#handset_tactile_bias) set and the SDK now subtracts.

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
**Throws**         ｜ E207<br>
**Notes**          ｜ The observed state, not the requested one. For example, it is `Connected` until `run()`
confirms the enable

---

### `Hand::get_state()`

```cpp
[[nodiscard]] HandState get_state() const;
void get_state(HandState& out) const;
```

Returns the latest values read from the robot hand. The form that takes `out` writes the same values into `out`.

- `out` has this hand's array lengths: copies into the existing storage and allocates no memory
- `out` was default-constructed or made for another model: the first call sets the array lengths
- To allocate nothing from the first call on: pass a `state` made with `HandState state(hand.get_description());`

**Parameters**     ｜ `out`: the [`HandState`](types_state.md#handstate) that receives the values<br>
**Returns**        ｜ `HandState` (the value-returning form)<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ The values from one call all come from the same cycle, and the SDK reads them separately
from [`get_diagnostics()`](#handget_diagnostics). In `Faulted`, they stay fixed at the values from when the
control and communication loop stopped

---

### `Hand::get_diagnostics()`

```cpp
[[nodiscard]] Diagnostics get_diagnostics() const;
void get_diagnostics(Diagnostics& out) const;
```

Returns the latest state of the communication, the control and communication loop, and the actuators. The form
that takes `out` writes the same values into `out`.

- `out` has this hand's array lengths: copies into the existing storage and allocates no memory
- `out` was default-constructed or made for another model: the first call sets the array lengths
- To allocate nothing from the first call on: pass a `diagnostics` made with
  `Diagnostics diagnostics(hand.get_description());`

**Parameters**     ｜ `out`: the [`Diagnostics`](types_diagnostics.md#diagnostics) that receives the values<br>
**Returns**        ｜ `Diagnostics` (the value-returning form)<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ `lifecycle`, `error_code`, `homing_state`, `rejected_command_count` and `issue` are the
values at the moment of the call, and the rest come from the last cycle. In `Faulted`, they stay fixed at the
values from when the control and communication loop stopped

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
**Notes**          ｜ Callable in any lifecycle state, and it returns the same value on a destroyed handle. It is the
same object that the free function [`get_description()`](types_description.md#get_description) returns for the
same model
