[← AIDIN Hand Gen2 SDK](../../README.md) | English | [한국어](../ko/07_cpp_api_reference.md)

# C++ API reference

The public symbols are organized by header file. A function entry contains the declaration and the contract, and a struct entry
contains the field table. The order of use and the background are in [6. C++ usage guide](06_cpp_usage_guide.md), and the fix for
each error code is in [13. Error messages and fixes](13_error_messages.md).

You include every public symbol with the following single header. The examples in the API reference use `ah2` as an alias.

```cpp
#include <aidin_hand2/aidin_hand2.hpp>   // every public symbol, in the aidin_hand2 namespace
namespace ah2 = aidin_hand2;             // the alias that the examples use
```

## Contents

&nbsp;&nbsp;[**1. Function list**](#1-function-list)<br>
&nbsp;&nbsp;[**2. Type list**](#2-type-list)

The documents for each header file are the following.

&nbsp;&nbsp;[**`hand/hand_manager.hpp`**](07_cpp_api_reference/hand_manager.md): `HandManager`<br>
&nbsp;&nbsp;[**`hand/hand.hpp`**](07_cpp_api_reference/hand.md): `Hand`<br>
&nbsp;&nbsp;[**`hand/hand_kinematics.hpp`**](07_cpp_api_reference/hand_kinematics.md): the kinematics functions<br>
&nbsp;&nbsp;[**`types/description.hpp`**](07_cpp_api_reference/types_description.md): `HandModel`, `HandDescription`, `HandInfo`, the array conventions<br>
&nbsp;&nbsp;[**`types/config.hpp`**](07_cpp_api_reference/types_config.md): `HandConfig`, the controller settings<br>
&nbsp;&nbsp;[**`types/command.hpp`**](07_cpp_api_reference/types_command.md): `CommandMode`, the 5 command structs<br>
&nbsp;&nbsp;[**`types/state.hpp`**](07_cpp_api_reference/types_state.md): `HandLifecycle`, `HandState`<br>
&nbsp;&nbsp;[**`types/diagnostics.hpp`**](07_cpp_api_reference/types_diagnostics.md): `Diagnostics`<br>
&nbsp;&nbsp;[**`types/error.hpp`**](07_cpp_api_reference/types_error.md): `Exception`, the error code constants<br>
&nbsp;&nbsp;[**`logging/logging.hpp`**](07_cpp_api_reference/logging.md): the log setting functions<br>
&nbsp;&nbsp;[**`version.hpp`**](07_cpp_api_reference/version.md): the version constants

---

## 1. Function list

Every public function. They are grouped by the file that declares them.

**[`hand/hand_manager.hpp`](07_cpp_api_reference/hand_manager.md)**

| Function | Role |
|---|---|
| [`HandManager::HandManager()`](07_cpp_api_reference/hand_manager.md#handmanagerhandmanager) | Creates an empty `HandManager` object<br>Moves from another `HandManager` object |
| [`HandManager::~HandManager()`](07_cpp_api_reference/hand_manager.md#handmanagerhandmanager-1) | Destroys every `HandCore` object it owns |
| [`HandManager::operator=`](07_cpp_api_reference/hand_manager.md#handmanageroperator) | Move assignment |
| [`HandManager::create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate) | Creates a `HandCore` object and returns a `Hand` object |
| [`HandManager::destroy()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy) | Destroys the one `HandCore` object that a `Hand` object points at |
| [`HandManager::destroy_all()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy_all) | Destroys every `HandCore` object it owns |

**[`hand/hand.hpp`](07_cpp_api_reference/hand.md)**

| Function | Role |
|---|---|
| [`Hand::connect()`](07_cpp_api_reference/hand.md#handconnect) | Connects to CAN and starts receiving data |
| [`Hand::disconnect()`](07_cpp_api_reference/hand.md#handdisconnect) | In the `Running` state, confirms the stop and then disconnects |
| [`Hand::run()`](07_cpp_api_reference/hand.md#handrun) | Confirms that the actuators are enabled and starts the control |
| [`Hand::stop()`](07_cpp_api_reference/hand.md#handstop) | Confirms the actuator stop and changes the lifecycle to `Connected` |
| [`Hand::home()`](07_cpp_api_reference/hand.md#handhome) | Runs homing and waits until it finishes (blocking) |
| [`Hand::clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) | Clears the actuator errors and changes the lifecycle to `Connected` |
| [`Hand::set_command()`](07_cpp_api_reference/hand.md#handset_command) | Passes one of the 5 command structs and selects the controller |
| [`Hand::get_command_mode()`](07_cpp_api_reference/hand.md#handget_command_mode) | The [`CommandMode`](07_cpp_api_reference/types_command.md#commandmode-enum) value of the last command that was set |
| [`Hand::set_max_effort()`](07_cpp_api_reference/hand.md#handset_max_effort) | Sets a common max effort or a max effort for each actuator |
| [`Hand::get_max_effort()`](07_cpp_api_reference/hand.md#handget_max_effort) | The max effort of each actuator in use |
| [`Hand::set_controller_config()`](07_cpp_api_reference/hand.md#handset_controller_config) | The settings of the joint position controller or the joint impedance controller |
| [`Hand::get_joint_position_config()`](07_cpp_api_reference/hand.md#handget_joint_position_config) | The joint position controller settings in use |
| [`Hand::get_joint_impedance_config()`](07_cpp_api_reference/hand.md#handget_joint_impedance_config) | The joint impedance controller settings in use |
| [`Hand::set_workspace_clamp()`](07_cpp_api_reference/hand.md#handset_workspace_clamp) | Sets the workspace clamp method |
| [`Hand::get_workspace_clamp()`](07_cpp_api_reference/hand.md#handget_workspace_clamp) | The workspace clamp method in use |
| [`Hand::set_tactile_bias()`](07_cpp_api_reference/hand.md#handset_tactile_bias) | Sets the tactile raw values of the next cycle as the bias |
| [`Hand::reset_tactile_bias()`](07_cpp_api_reference/hand.md#handreset_tactile_bias) | Resets the tactile bias to `0` |
| [`Hand::get_tactile_bias()`](07_cpp_api_reference/hand.md#handget_tactile_bias) | The tactile bias that was set ([`TactileState`](07_cpp_api_reference/types_state.md#tactilestate-class)) |
| [`Hand::get_lifecycle()`](07_cpp_api_reference/hand.md#handget_lifecycle) | The current lifecycle ([`HandLifecycle`](07_cpp_api_reference/types_state.md#handlifecycle-enum)) |
| [`Hand::get_state()`](07_cpp_api_reference/hand.md#handget_state) | Reads the latest [`HandState`](07_cpp_api_reference/types_state.md#handstate-struct) values |
| [`Hand::get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics) | Reads the latest [`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics-struct) values |
| [`Hand::get_hand_info()`](07_cpp_api_reference/hand.md#handget_hand_info) | The [`HandInfo`](07_cpp_api_reference/types_description.md#handinfo-struct) that the robot hand reported at connection |
| [`Hand::get_description()`](07_cpp_api_reference/hand.md#handget_description) | The [`HandDescription`](07_cpp_api_reference/types_description.md#handdescription-struct) of the robot hand model that you specified in the `hand_model` field |

**[`hand/hand_kinematics.hpp`](07_cpp_api_reference/hand_kinematics.md)**

| Function | Role |
|---|---|
| [`fk_actuator_to_joint()`](07_cpp_api_reference/hand_kinematics.md#fk_actuator_to_joint-function) | Encoder counts → joint angles |
| [`ik_joint_to_actuator()`](07_cpp_api_reference/hand_kinematics.md#ik_joint_to_actuator-function) | Active joint angles → encoder counts |

**[`types/description.hpp`](07_cpp_api_reference/types_description.md)**

| Function | Role |
|---|---|
| [`to_string(Finger)`](07_cpp_api_reference/types_description.md#finger-enum) | The name of a finger |
| [`to_string(TactileArea)`](07_cpp_api_reference/types_description.md#tactilearea-enum) | The name of a tactile area |
| [`to_string(HandModel)`](07_cpp_api_reference/types_description.md#handmodel-enum) | `HandModel` → string |
| [`parse_hand_model()`](07_cpp_api_reference/types_description.md#parse_hand_model-function) | String → `HandModel` |
| [`get_description()`](07_cpp_api_reference/types_description.md#get_description-function) | `HandModel` → `HandDescription` |

**[`types/config.hpp`](07_cpp_api_reference/types_config.md)**

| Function | Role |
|---|---|
| [`to_string(ConnectionMode)`](07_cpp_api_reference/types_config.md#connectionmode-enum) | The name of a connection mode |
| [`to_string(SafetyPolicy)`](07_cpp_api_reference/types_config.md#safetypolicy-enum) | The name of a safety policy |
| [`to_string(WorkspaceClamp)`](07_cpp_api_reference/types_config.md#workspaceclamp-enum) | The name of a workspace projection method |
| [`HandConfig::HandConfig()`](07_cpp_api_reference/types_config.md#handconfighandconfig) | You specify the 3 required fields as arguments, and the other fields get their defaults |
| [`JointImpedanceConfig::JointImpedanceConfig(HandDescription)`](07_cpp_api_reference/types_config.md#jointimpedanceconfigjointimpedanceconfig) | A `JointImpedanceConfig` object with every field initialized to its default |

**[`types/command.hpp`](07_cpp_api_reference/types_command.md)**

| Function | Role |
|---|---|
| [`to_string(CommandMode)`](07_cpp_api_reference/types_command.md#commandmode-enum) | The name of a command kind |
| [`JointPositionCommand::JointPositionCommand(HandDescription)`](07_cpp_api_reference/types_command.md#jointpositioncommandjointpositioncommand) | A command whose `target` field has the length `active_joint_count` and is all `0` |
| [`JointPositionCommand::clamp(HandDescription, WorkspaceClamp)`](07_cpp_api_reference/types_command.md#jointpositioncommandclamp) | Projects the `target` field into the workspace |
| [`JointImpedanceCommand::JointImpedanceCommand(HandDescription)`](07_cpp_api_reference/types_command.md#jointimpedancecommandjointimpedancecommand) | A command whose `target` field has the length `active_joint_count` and is all `0` |
| [`JointImpedanceCommand::clamp(HandDescription, WorkspaceClamp)`](07_cpp_api_reference/types_command.md#jointimpedancecommandclamp) | Projects the `target` field into the workspace |
| [`ActuatorPositionCommand::ActuatorPositionCommand(HandDescription)`](07_cpp_api_reference/types_command.md#actuatorpositioncommandactuatorpositioncommand) | A command whose `target` field has the length `actuator_count` and is all `0` |
| [`ActuatorEffortCommand::ActuatorEffortCommand(HandDescription)`](07_cpp_api_reference/types_command.md#actuatoreffortcommandactuatoreffortcommand) | A command whose `target` field has the length `actuator_count` and is all `0` |

**[`types/state.hpp`](07_cpp_api_reference/types_state.md)**

| Function | Role |
|---|---|
| [`to_string(HandLifecycle)`](07_cpp_api_reference/types_state.md#handlifecycle-enum) | The name of a lifecycle |
| [`to_string(HomingState)`](07_cpp_api_reference/types_state.md#homingstate-enum) | The name of a homing state |
| [`to_string(SetpointMode)`](07_cpp_api_reference/types_state.md#setpointmode-enum) | The name of the kind of value sent to the actuators |
| [`to_string(CommandSource)`](07_cpp_api_reference/types_state.md#commandsource-enum) | The name of what controls the robot hand |
| [`HandState::HandState(HandDescription)`](07_cpp_api_reference/types_state.md#handstatehandstate) | A `HandState` object whose arrays all have the length of the count fields of the `HandDescription` struct |
| [`TactileState::TactileState(HandDescription)`](07_cpp_api_reference/types_state.md#tactilestate-class) | A `TactileState` object initialized to as many `0` values as the `taxel_count` field of the `HandDescription` struct |
| [`TactileState::operator[]`](07_cpp_api_reference/types_state.md#tactilestate-class) | The [`Taxels`](07_cpp_api_reference/types_state.md#taxels-class) object of one tactile area |
| [`Taxels::operator[]`](07_cpp_api_reference/types_state.md#taxels-class) | The value of one taxel in an area |

**[`types/diagnostics.hpp`](07_cpp_api_reference/types_diagnostics.md)**

| Function | Role |
|---|---|
| [`to_string(Alert)`](07_cpp_api_reference/types_diagnostics.md#alert-enum) | The name of an alert level |
| [`to_string(ActuatorErrorCode)`](07_cpp_api_reference/types_diagnostics.md#actuatorerrorcode-enum) | The name of an actuator error code |
| [`to_string(ActuatorIssue)`](07_cpp_api_reference/types_diagnostics.md#actuatorissue-enum) | The name of a problem that the SDK recorded |
| [`to_string(CommsStatus)`](07_cpp_api_reference/types_diagnostics.md#commsstatus-enum) | The name of a communication status |
| [`Diagnostics::Diagnostics(HandDescription)`](07_cpp_api_reference/types_diagnostics.md#diagnosticsdiagnostics) | A `Diagnostics` object whose arrays all have the length of the count fields of the `HandDescription` struct |

**[`types/error.hpp`](07_cpp_api_reference/types_error.md)**

| Function | Role |
|---|---|
| [`Exception::Exception()`](07_cpp_api_reference/types_error.md#exceptionexception) | Creates an exception from an error code and a message<br>Includes the constructor that also takes a `HandSide` value |
| [`Exception::code()`](07_cpp_api_reference/types_error.md#exceptioncode) | Returns the error code |
| [`can_reconnect()`](07_cpp_api_reference/types_error.md#can_reconnect-function) | Whether an error code or an exception is a failure that a retry can recover |

**[`logging/logging.hpp`](07_cpp_api_reference/logging.md)**

| Function | Role |
|---|---|
| [`set_log_level()`](07_cpp_api_reference/logging.md#set_log_level-function) | The minimum level of the console sink |
| [`set_log_to_console()`](07_cpp_api_reference/logging.md#set_log_to_console-function) | Whether to use the console sink |
| [`set_log_to_file()`](07_cpp_api_reference/logging.md#set_log_to_file-function) | Whether to use the file sink |
| [`set_log_directory()`](07_cpp_api_reference/logging.md#set_log_directory-function) | The folder to write the log files in |
| [`flush_log()`](07_cpp_api_reference/logging.md#flush_log-function) | Writes the remaining log |
| [`set_log_callback()`](07_cpp_api_reference/logging.md#set_log_callback-function) | The callback of the application that receives the log |

## 2. Type list

Every public enum, struct, class, namespace, alias and constant. They are grouped by the file that declares them.

**[`hand/hand_manager.hpp`](07_cpp_api_reference/hand_manager.md)**

| Type | Kind | Role |
|---|---|---|
| [`HandManager`](07_cpp_api_reference/hand_manager.md#handmanager-class) | class | A factory that creates and destroys `HandCore` objects |

**[`hand/hand.hpp`](07_cpp_api_reference/hand.md)**

| Type | Kind | Role |
|---|---|---|
| [`Hand`](07_cpp_api_reference/hand.md#hand-class) | class | A handle that points at one `HandCore` object |

**[`types/description.hpp`](07_cpp_api_reference/types_description.md)**

| Type | Kind | Role |
|---|---|---|
| [`HandSide`](07_cpp_api_reference/types_description.md#handside-enum) | enum | Left hand / right hand |
| [`Finger`](07_cpp_api_reference/types_description.md#finger-enum) | enum | The kind of finger |
| [`TactileArea`](07_cpp_api_reference/types_description.md#tactilearea-enum) | enum | The kind of tactile area |
| [`HandModel`](07_cpp_api_reference/types_description.md#handmodel-enum) | enum | The robot hand model |
| [`HandDescription`](07_cpp_api_reference/types_description.md#handdescription-struct) | struct | The array lengths, orders and names of a model |
| [`HandInfo`](07_cpp_api_reference/types_description.md#handinfo-struct) | struct | The information that the robot hand reported at connection |

**[`types/config.hpp`](07_cpp_api_reference/types_config.md)**

| Type | Kind | Role |
|---|---|---|
| [`ConnectionMode`](07_cpp_api_reference/types_config.md#connectionmode-enum) | enum | The connection mode of the robot hand |
| [`SafetyPolicy`](07_cpp_api_reference/types_config.md#safetypolicy-enum) | enum | The safety policy that applies to actuator errors and lost tactile data |
| [`WorkspaceClamp`](07_cpp_api_reference/types_config.md#workspaceclamp-enum) | enum | The workspace clamp method |
| [`HandConfig`](07_cpp_api_reference/types_config.md#handconfig-struct) | struct | The settings that you pass to the [`HandManager::create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate) function |
| [`JointPositionConfig`](07_cpp_api_reference/types_config.md#jointpositionconfig-struct) | struct | The low-pass filter and deadband settings of the joint position controller |
| [`JointImpedanceConfig`](07_cpp_api_reference/types_config.md#jointimpedanceconfig-struct) | struct | The stiffness and low-pass filter settings of the joint impedance controller |

**[`types/command.hpp`](07_cpp_api_reference/types_command.md)**

| Type | Kind | Role |
|---|---|---|
| [`CommandMode`](07_cpp_api_reference/types_command.md#commandmode-enum) | enum | The kind of command struct |
| [`Idle`](07_cpp_api_reference/types_command.md#idle-struct) | struct | A command that sends effort `0` to every actuator |
| [`JointPositionCommand`](07_cpp_api_reference/types_command.md#jointpositioncommand-struct) | struct | A joint angle command that the joint position controller processes |
| [`JointImpedanceCommand`](07_cpp_api_reference/types_command.md#jointimpedancecommand-struct) | struct | A joint angle command that the joint impedance controller processes |
| [`ActuatorPositionCommand`](07_cpp_api_reference/types_command.md#actuatorpositioncommand-struct) | struct | An actuator position command |
| [`ActuatorEffortCommand`](07_cpp_api_reference/types_command.md#actuatoreffortcommand-struct) | struct | An actuator effort command |

**[`types/state.hpp`](07_cpp_api_reference/types_state.md)**

| Type | Kind | Role |
|---|---|---|
| [`HandLifecycle`](07_cpp_api_reference/types_state.md#handlifecycle-enum) | enum | The 4 lifecycle values of the `Hand` class |
| [`HomingState`](07_cpp_api_reference/types_state.md#homingstate-enum) | enum | The homing progress |
| [`SetpointMode`](07_cpp_api_reference/types_state.md#setpointmode-enum) | enum | The kind of value sent to the actuators |
| [`CommandSource`](07_cpp_api_reference/types_state.md#commandsource-enum) | enum | What controls the robot hand in this cycle |
| [`HandState`](07_cpp_api_reference/types_state.md#handstate-struct) | struct | The values that you read with the [`Hand::get_state()`](07_cpp_api_reference/hand.md#handget_state) function |
| [`ActuatorState`](07_cpp_api_reference/types_state.md#actuatorstate-struct) | struct | The position, velocity and current of each actuator |
| [`JointState`](07_cpp_api_reference/types_state.md#jointstate-struct) | struct | The angle, velocity and estimated torque of each joint |
| [`TactileState`](07_cpp_api_reference/types_state.md#tactilestate-class) | class | The raw values of the tactile sensors |
| [`Taxels`](07_cpp_api_reference/types_state.md#taxels-class) | class | A view for reading the values of one tactile area |
| [`CommandedState`](07_cpp_api_reference/types_state.md#commandedstate-struct) | struct | The command of this cycle and the values sent to the actuators |

**[`types/diagnostics.hpp`](07_cpp_api_reference/types_diagnostics.md)**

| Type | Kind | Role |
|---|---|---|
| [`Alert`](07_cpp_api_reference/types_diagnostics.md#alert-enum) | enum | The alert level |
| [`ActuatorErrorCode`](07_cpp_api_reference/types_diagnostics.md#actuatorerrorcode-enum) | enum | The error that an actuator reported |
| [`ActuatorIssue`](07_cpp_api_reference/types_diagnostics.md#actuatorissue-enum) | enum | A problem that the SDK detected and recorded for each actuator |
| [`ActuatorHealth`](07_cpp_api_reference/types_diagnostics.md#actuatorhealth-struct) | struct | The enable state, the error and the problem of one actuator |
| [`LoopHealth`](07_cpp_api_reference/types_diagnostics.md#loophealth-struct) | struct | The period and the processing time of the control and communication loop |
| [`CommsStatus`](07_cpp_api_reference/types_diagnostics.md#commsstatus-enum) | enum | The receive and transmit status of each data kind |
| [`CommsHealth`](07_cpp_api_reference/types_diagnostics.md#commshealth-struct) | struct | The receive and transmit status and the period of each data kind |
| [`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics-struct) | struct | The values that you read with the [`Hand::get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics) function |

**[`types/error.hpp`](07_cpp_api_reference/types_error.md)**

| Type | Kind | Role |
|---|---|---|
| [`Exception`](07_cpp_api_reference/types_error.md#exception-class) | class | The exception that a failed public call throws |
| [`error_code`](07_cpp_api_reference/types_error.md#error_code-namespace) | namespace | The error code constants |

**[`logging/logging.hpp`](07_cpp_api_reference/logging.md)**

| Type | Kind | Role |
|---|---|---|
| [`LogLevel`](07_cpp_api_reference/logging.md#loglevel-enum) | enum | The log level |
| [`LogRecord`](07_cpp_api_reference/logging.md#logrecord-struct) | struct | One log line that is passed to the callback |
| [`LogCallback`](07_cpp_api_reference/logging.md#set_log_callback-function) | alias | The type of the callback function |

**[`version.hpp`](07_cpp_api_reference/version.md)**

| Type | Kind | Role |
|---|---|---|
| [Version constants](07_cpp_api_reference/version.md) | constant | `kVersionMajor`, `kVersionMinor`, `kVersionPatch`, `kVersionString` |
