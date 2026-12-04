[← AIDIN Hand Gen2 SDK](../../README.md) | English | [한국어](../ko/07_cpp_api_reference.md)

# C++ API Reference

The public symbols, organized by header file. Function entries carry the declaration and the contract,
and struct entries carry a field table. The order of use and the background are in the
[C++ usage guide](06_cpp_usage_guide.md), and the fix for each error code is in
[Error messages](13_error_messages.md).

```cpp
#include <aidin_hand2/aidin_hand2.hpp>   // every public symbol, namespace aidin_hand2
namespace ah2 = aidin_hand2;             // the alias used in the examples of this document
```

Function entries follow the order **Parameters → Returns → Throws → Preconditions → Postconditions → Notes**
and leave out the lines that do not apply.

## Contents

&nbsp;&nbsp;[**1. Function index**](#1-function-index)<br>
&nbsp;&nbsp;[**2. Type index**](#2-type-index)

The documents for each header file are below.

&nbsp;&nbsp;[**`hand/hand_manager.hpp`**](07_cpp_api_reference/hand_manager.md): `HandManager`<br>
&nbsp;&nbsp;[**`hand/hand.hpp`**](07_cpp_api_reference/hand.md): `Hand`<br>
&nbsp;&nbsp;[**`hand/hand_kinematics.hpp`**](07_cpp_api_reference/hand_kinematics.md): FK / IK<br>
&nbsp;&nbsp;[**`types/description.hpp`**](07_cpp_api_reference/types_description.md): `HandSide`, `Finger`, `TactileArea`, `HandModel`, `HandDescription`, `get_description()`, `HandInfo`, array conventions<br>
&nbsp;&nbsp;[**`types/config.hpp`**](07_cpp_api_reference/types_config.md): `ConnectionMode`, `SafetyPolicy`, `HandConfig`, controller settings<br>
&nbsp;&nbsp;[**`types/command.hpp`**](07_cpp_api_reference/types_command.md): `CommandMode` and the 5 commands<br>
&nbsp;&nbsp;[**`types/state.hpp`**](07_cpp_api_reference/types_state.md): `HandLifecycle`, `HomingState`, `HandState`, `TactileState`, `Taxels`<br>
&nbsp;&nbsp;[**`types/diagnostics.hpp`**](07_cpp_api_reference/types_diagnostics.md): `Alert`, actuator error codes, `Diagnostics`<br>
&nbsp;&nbsp;[**`types/error.hpp`**](07_cpp_api_reference/types_error.md): `Exception`, `can_reconnect()`, error code constants (`types/error_codes.hpp`)<br>
&nbsp;&nbsp;[**`logging/logging.hpp`**](07_cpp_api_reference/logging.md): `LogLevel`, `LogRecord`, the logging functions<br>
&nbsp;&nbsp;[**`version.hpp`**](07_cpp_api_reference/version.md): version constants and `find_package`

---

## 1. Function index

Every public function, grouped by the file that declares it. The names are in qualified form: a name
with `::` is a member of that class or struct, and a name without `::` is a free function at the
`aidin_hand2` namespace level.

**[`hand/hand_manager.hpp`](07_cpp_api_reference/hand_manager.md)**

| Function | Role |
|---|---|
| [`HandManager::HandManager()`](07_cpp_api_reference/hand_manager.md#handmanagerhandmanager) | Create an empty manager, or move from another one |
| [`HandManager::~HandManager()`](07_cpp_api_reference/hand_manager.md#handmanagerhandmanager-1) | Shut down every hand it owns |
| [`HandManager::operator=`](07_cpp_api_reference/hand_manager.md#handmanageroperator) | Move assignment |
| [`HandManager::create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate) | Create a `Hand` |
| [`HandManager::destroy()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy) | Shut down one `Hand` and invalidate its handles |
| [`HandManager::destroy_all()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy_all) | Shut down every `Hand` it owns |

**[`hand/hand.hpp`](07_cpp_api_reference/hand.md)**

| Function | Role |
|---|---|
| [`Hand::connect()`](07_cpp_api_reference/hand.md#handconnect) | Connect to CAN and start receiving |
| [`Hand::disconnect()`](07_cpp_api_reference/hand.md#handdisconnect) | Quick stop if needed, then disconnect |
| [`Hand::clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) | Clear the actuator errors and return to `Connected` |
| [`Hand::run()`](07_cpp_api_reference/hand.md#handrun) | Confirm the actuator enable and start control |
| [`Hand::stop()`](07_cpp_api_reference/hand.md#handstop) | Confirm the actuator quick stop and return to `Connected` |
| [`Hand::home()`](07_cpp_api_reference/hand.md#handhome) | Wait until homing completes (blocking) |
| [`Hand::set_command(Idle)`](07_cpp_api_reference/hand.md#handset_command) | Zero output |
| [`Hand::set_command(JointPositionCommand)`](07_cpp_api_reference/hand.md#handset_command) | Joint position target |
| [`Hand::set_command(JointImpedanceCommand)`](07_cpp_api_reference/hand.md#handset_command) | Joint impedance target |
| [`Hand::set_command(ActuatorPositionCommand)`](07_cpp_api_reference/hand.md#handset_command) | Actuator position target |
| [`Hand::set_command(ActuatorEffortCommand)`](07_cpp_api_reference/hand.md#handset_command) | Actuator effort target |
| [`Hand::get_command_mode()`](07_cpp_api_reference/hand.md#handget_command_mode) | The [`CommandMode`](07_cpp_api_reference/types_command.md#enum-commandmode) of the last latched command |
| [`Hand::set_max_effort(double)`](07_cpp_api_reference/hand.md#handset_max_effort) | One effort ceiling for every actuator |
| [`Hand::set_max_effort(vector<double>)`](07_cpp_api_reference/hand.md#handset_max_effort) | Per-actuator effort ceiling |
| [`Hand::get_max_effort()`](07_cpp_api_reference/hand.md#handget_max_effort) | The per-actuator effort ceiling in effect |
| [`Hand::set_controller_config()`](07_cpp_api_reference/hand.md#handset_controller_config) | Joint position filter or joint impedance gains |
| [`Hand::get_joint_position_config()`](07_cpp_api_reference/hand.md#handget_joint_position_config) | The joint position settings in effect |
| [`Hand::get_joint_impedance_config()`](07_cpp_api_reference/hand.md#handget_joint_impedance_config) | The joint impedance settings in effect |
| [`Hand::set_tactile_bias()`](07_cpp_api_reference/hand.md#handset_tactile_bias) | Take the current tactile values as the bias |
| [`Hand::reset_tactile_bias()`](07_cpp_api_reference/hand.md#handreset_tactile_bias) | Return the tactile bias to `0` |
| [`Hand::get_tactile_bias()`](07_cpp_api_reference/hand.md#handget_tactile_bias) | The [`TactileState`](07_cpp_api_reference/types_state.md#tactilestate) being subtracted |
| [`Hand::get_lifecycle()`](07_cpp_api_reference/hand.md#handget_lifecycle) | The observed [`HandLifecycle`](07_cpp_api_reference/types_state.md#enum-handlifecycle) |
| [`Hand::get_state()`](07_cpp_api_reference/hand.md#handget_state) | The latest [`HandState`](07_cpp_api_reference/types_state.md#handstate) |
| [`Hand::get_state(HandState&)`](07_cpp_api_reference/hand.md#handget_state) | Copy the latest `HandState` into the value passed in |
| [`Hand::get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics) | The latest [`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics) |
| [`Hand::get_diagnostics(Diagnostics&)`](07_cpp_api_reference/hand.md#handget_diagnostics) | Copy the latest `Diagnostics` into the value passed in |
| [`Hand::get_hand_info()`](07_cpp_api_reference/hand.md#handget_hand_info) | The [`HandInfo`](07_cpp_api_reference/types_description.md#handinfo) that the robot hand reported |
| [`Hand::get_description()`](07_cpp_api_reference/hand.md#handget_description) | The [`HandDescription`](07_cpp_api_reference/types_description.md#handdescription) of this hand's model |

**[`hand/hand_kinematics.hpp`](07_cpp_api_reference/hand_kinematics.md)**

| Function | Role |
|---|---|
| [`fk_actuator_to_joint(HandModel, vector<int>)`](07_cpp_api_reference/hand_kinematics.md#fk_actuator_to_joint) | Actuator encoders → joint angles |
| [`fk_actuator_to_joint(HandModel, vector<int>, vector<double>&)`](07_cpp_api_reference/hand_kinematics.md#fk_actuator_to_joint) | Actuator encoders → joint angles, written into the vector passed in |
| [`ik_joint_to_actuator(HandModel, vector<double>)`](07_cpp_api_reference/hand_kinematics.md#ik_joint_to_actuator) | Active joint angles → actuator encoders |
| [`ik_joint_to_actuator(HandModel, vector<double>, vector<int>&)`](07_cpp_api_reference/hand_kinematics.md#ik_joint_to_actuator) | Active joint angles → actuator encoders, written into the vector passed in |

**[`types/description.hpp`](07_cpp_api_reference/types_description.md)**

| Function | Role |
|---|---|
| [`to_string(Finger)`](07_cpp_api_reference/types_description.md#enum-finger) | The finger name |
| [`to_string(TactileArea)`](07_cpp_api_reference/types_description.md#enum-tactilearea) | The tactile area name |
| [`to_string(HandModel)`](07_cpp_api_reference/types_description.md#to_string) | `HandModel` → string |
| [`parse_hand_model()`](07_cpp_api_reference/types_description.md#parse_hand_model) | string → `HandModel` |
| [`get_description()`](07_cpp_api_reference/types_description.md#get_description) | `HandModel` → `HandDescription` |

**[`types/config.hpp`](07_cpp_api_reference/types_config.md)**

| Function | Role |
|---|---|
| [`to_string(ConnectionMode)`](07_cpp_api_reference/types_config.md#enum-connectionmode) | The connection mode name |
| [`to_string(SafetyPolicy)`](07_cpp_api_reference/types_config.md#enum-safetypolicy) | The safety policy name |
| [`HandConfig::HandConfig()`](07_cpp_api_reference/types_config.md#handconfighandconfig) | A config that takes the required fields and fills the rest with the defaults |
| [`JointImpedanceConfig::JointImpedanceConfig(HandDescription)`](07_cpp_api_reference/types_config.md#jointimpedanceconfigjointimpedanceconfig) | Joint impedance settings with the model defaults |

**[`types/command.hpp`](07_cpp_api_reference/types_command.md)**

| Function | Role |
|---|---|
| [`to_string(CommandMode)`](07_cpp_api_reference/types_command.md#enum-commandmode) | The command kind name |
| [`JointPositionCommand::JointPositionCommand(HandDescription)`](07_cpp_api_reference/types_command.md#jointpositioncommandjointpositioncommand) | A command whose `target` holds one `0` per active joint |
| [`JointPositionCommand::clamp(HandDescription)`](07_cpp_api_reference/types_command.md#jointpositioncommandclamp) | Project the target into the joint limits |
| [`JointImpedanceCommand::JointImpedanceCommand(HandDescription)`](07_cpp_api_reference/types_command.md#jointimpedancecommandjointimpedancecommand) | A command whose `target` holds one `0` per active joint |
| [`JointImpedanceCommand::clamp(HandDescription)`](07_cpp_api_reference/types_command.md#jointimpedancecommandclamp) | Project the target into the joint limits |
| [`ActuatorPositionCommand::ActuatorPositionCommand(HandDescription)`](07_cpp_api_reference/types_command.md#actuatorpositioncommandactuatorpositioncommand) | A command whose `target` holds one `0` per actuator |
| [`ActuatorEffortCommand::ActuatorEffortCommand(HandDescription)`](07_cpp_api_reference/types_command.md#actuatoreffortcommandactuatoreffortcommand) | A command whose `target` holds one `0` per actuator |

**[`types/state.hpp`](07_cpp_api_reference/types_state.md)**

| Function | Role |
|---|---|
| [`to_string(HandLifecycle)`](07_cpp_api_reference/types_state.md#enum-handlifecycle) | The lifecycle name |
| [`to_string(HomingState)`](07_cpp_api_reference/types_state.md#enum-homingstate) | The homing state name |
| [`to_string(SetpointMode)`](07_cpp_api_reference/types_state.md#enum-setpointmode) | The name of the kind of value sent to the actuators |
| [`to_string(CommandSource)`](07_cpp_api_reference/types_state.md#enum-commandsource) | The name of what controlled the robot hand |
| [`HandState::HandState(HandDescription)`](07_cpp_api_reference/types_state.md#handstatehandstate) | A `HandState` whose arrays have the model's lengths |
| [`TactileState::operator[]`](07_cpp_api_reference/types_state.md#tactilestate) | The [`Taxels`](07_cpp_api_reference/types_state.md#taxels) of one tactile area |
| [`Taxels::operator[]`](07_cpp_api_reference/types_state.md#taxels) | The value of one taxel in the area |

**[`types/diagnostics.hpp`](07_cpp_api_reference/types_diagnostics.md)**

| Function | Role |
|---|---|
| [`to_string(Alert)`](07_cpp_api_reference/types_diagnostics.md#enum-alert) | The diagnostics summary name |
| [`to_string(ActuatorErrorCode)`](07_cpp_api_reference/types_diagnostics.md#enum-actuatorerrorcode) | The actuator error code name |
| [`to_string(ActuatorIssue)`](07_cpp_api_reference/types_diagnostics.md#enum-actuatorissue) | The name of the issue that the SDK recorded |
| [`Diagnostics::Diagnostics(HandDescription)`](07_cpp_api_reference/types_diagnostics.md#diagnosticsdiagnostics) | A `Diagnostics` whose arrays have the model's lengths |

**[`types/error.hpp`](07_cpp_api_reference/types_error.md)**

| Function | Role |
|---|---|
| [`Exception::Exception()`](07_cpp_api_reference/types_error.md#exceptionexception) | Build an exception from a robot hand, an error code and a message |
| [`Exception::code()`](07_cpp_api_reference/types_error.md#exceptioncode) | Return the error code |
| [`can_reconnect()`](07_cpp_api_reference/types_error.md#can_reconnect) | Whether reconnecting might fix the failure |

**[`logging/logging.hpp`](07_cpp_api_reference/logging.md)**

| Function | Role |
|---|---|
| [`set_log_level()`](07_cpp_api_reference/logging.md#set_log_level) | The minimum level of the console sink |
| [`set_log_to_console()`](07_cpp_api_reference/logging.md#set_log_to_console) | Turn the console sink on or off |
| [`set_log_to_file()`](07_cpp_api_reference/logging.md#set_log_to_file) | Turn the file sink on or off |
| [`set_log_directory()`](07_cpp_api_reference/logging.md#set_log_directory) | The folder that the log files go to |
| [`flush_log()`](07_cpp_api_reference/logging.md#flush_log) | Send out the log that remains |
| [`set_log_callback()`](07_cpp_api_reference/logging.md#set_log_callback) | Relay to an application logger |

## 2. Type index

Every enum, struct, class and alias, grouped by the file that declares it.

**[`hand/hand_manager.hpp`](07_cpp_api_reference/hand_manager.md)**

| Type | Kind | Role |
|---|---|---|
| [`HandManager`](07_cpp_api_reference/hand_manager.md#handmanager) | class | Move-only type that creates and owns a hand's resources |

**[`hand/hand.hpp`](07_cpp_api_reference/hand.md)**

| Type | Kind | Role |
|---|---|---|
| [`Hand`](07_cpp_api_reference/hand.md#hand) | class | The handle that connects, controls and queries |

**[`types/description.hpp`](07_cpp_api_reference/types_description.md)**

| Type | Kind | Role |
|---|---|---|
| [`HandSide`](07_cpp_api_reference/types_description.md#enum-handside) | enum | Left or right |
| [`Finger`](07_cpp_api_reference/types_description.md#enum-finger) | enum | The kind of finger |
| [`TactileArea`](07_cpp_api_reference/types_description.md#enum-tactilearea) | enum | The kind of tactile area |
| [`HandModel`](07_cpp_api_reference/types_description.md#enum-handmodel) | enum | The robot hand's model |
| [`HandDescription`](07_cpp_api_reference/types_description.md#handdescription) | struct | The array lengths, orders and names of a model |
| [`HandInfo`](07_cpp_api_reference/types_description.md#handinfo) | struct | The information that the robot hand reported |

**[`types/config.hpp`](07_cpp_api_reference/types_config.md)**

| Type | Kind | Role |
|---|---|---|
| [`ConnectionMode`](07_cpp_api_reference/types_config.md#enum-connectionmode) | enum | The CAN frames that the SDK uses |
| [`SafetyPolicy`](07_cpp_api_reference/types_config.md#enum-safetypolicy) | enum | How strictly the SDK handles actuator errors and lost tactile frames |
| [`HandConfig`](07_cpp_api_reference/types_config.md#handconfig) | struct | The settings that you pass to [`HandManager::create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate) |
| [`JointPositionConfig`](07_cpp_api_reference/types_config.md#jointpositionconfig) | struct | The filter settings of the joint position controller |
| [`JointImpedanceConfig`](07_cpp_api_reference/types_config.md#jointimpedanceconfig) | struct | The gain settings of the joint impedance controller |

**[`types/command.hpp`](07_cpp_api_reference/types_command.md)**

| Type | Kind | Role |
|---|---|---|
| [`CommandMode`](07_cpp_api_reference/types_command.md#enum-commandmode) | enum | The active controller |
| [`Idle`](07_cpp_api_reference/types_command.md#idle) | struct | Set the effort of every actuator to `0` |
| [`JointPositionCommand`](07_cpp_api_reference/types_command.md#jointpositioncommand) | struct | Joint position target |
| [`JointImpedanceCommand`](07_cpp_api_reference/types_command.md#jointimpedancecommand) | struct | Joint impedance target |
| [`ActuatorPositionCommand`](07_cpp_api_reference/types_command.md#actuatorpositioncommand) | struct | Actuator position target |
| [`ActuatorEffortCommand`](07_cpp_api_reference/types_command.md#actuatoreffortcommand) | struct | Actuator effort target |

**[`types/state.hpp`](07_cpp_api_reference/types_state.md)**

| Type | Kind | Role |
|---|---|---|
| [`HandLifecycle`](07_cpp_api_reference/types_state.md#enum-handlifecycle) | enum | The 4 states of a `Hand` |
| [`HomingState`](07_cpp_api_reference/types_state.md#enum-homingstate) | enum | The origin state |
| [`SetpointMode`](07_cpp_api_reference/types_state.md#enum-setpointmode) | enum | The kind of value sent to the actuators |
| [`CommandSource`](07_cpp_api_reference/types_state.md#enum-commandsource) | enum | What controlled the robot hand this cycle |
| [`HandState`](07_cpp_api_reference/types_state.md#handstate) | struct | What [`Hand::get_state()`](07_cpp_api_reference/hand.md#handget_state) returns |
| [`ActuatorState`](07_cpp_api_reference/types_state.md#actuatorstate) | struct | Position, velocity and current of each actuator |
| [`JointState`](07_cpp_api_reference/types_state.md#jointstate) | struct | Angle, velocity and estimated torque of each joint |
| [`TactileState`](07_cpp_api_reference/types_state.md#tactilestate) | class | Raw values of the tactile sensors |
| [`Taxels`](07_cpp_api_reference/types_state.md#taxels) | class | A view that reads the values of one tactile area |
| [`CommandedState`](07_cpp_api_reference/types_state.md#commandedstate) | struct | The command of this cycle and the value sent to the actuators |

**[`types/diagnostics.hpp`](07_cpp_api_reference/types_diagnostics.md)**

| Type | Kind | Role |
|---|---|---|
| [`Alert`](07_cpp_api_reference/types_diagnostics.md#enum-alert) | enum | One value that summarizes all the diagnostics |
| [`ActuatorErrorCode`](07_cpp_api_reference/types_diagnostics.md#enum-actuatorerrorcode) | enum | The error code that an actuator reported |
| [`ActuatorIssue`](07_cpp_api_reference/types_diagnostics.md#enum-actuatorissue) | enum | A problem that the SDK recorded about an actuator |
| [`ActuatorHealth`](07_cpp_api_reference/types_diagnostics.md#actuatorhealth) | struct | The enable, issue and error code of one actuator |
| [`LoopHealth`](07_cpp_api_reference/types_diagnostics.md#loophealth) | struct | The period and compute time of the control and communication loop |
| [`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics) | struct | What [`Hand::get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics) returns |

**[`types/error.hpp`](07_cpp_api_reference/types_error.md)**

| Type | Kind | Role |
|---|---|---|
| [`Exception`](07_cpp_api_reference/types_error.md#exception--stdruntime_error) | class | The exception that a public call throws |
| [`error_code`](07_cpp_api_reference/types_error.md#namespace-error_code) | namespace | Error code constants |

**[`logging/logging.hpp`](07_cpp_api_reference/logging.md)**

| Type | Kind | Role |
|---|---|---|
| [`LogLevel`](07_cpp_api_reference/logging.md#enum-loglevel) | enum | The log level |
| [`LogRecord`](07_cpp_api_reference/logging.md#logrecord) | struct | One log line that the callback receives |
| [`LogCallback`](07_cpp_api_reference/logging.md#type-aliases) | alias | The callback shape |

**[`version.hpp`](07_cpp_api_reference/version.md)**

| Type | Kind | Role |
|---|---|---|
| version constants | `constexpr` | `kVersionMajor` · `kVersionMinor` · `kVersionPatch` · `kVersionString` |
