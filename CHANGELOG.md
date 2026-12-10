# Changelog

All notable changes to the AIDIN Hand Gen2 SDK are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/), and this
project adheres to [Semantic Versioning](https://semver.org/). The interface covered by that
versioning is the public C++ API — the headers under `include/aidin_hand2/` and the CMake package.

## [Unreleased]

## [1.0.0] - 2026-12-11

### Notable changes

- Setup
  - `HandConfig` has the `connection_mode`, `actuator_safety_policy` and `tactile_safety_policy`
    fields, and the `auto_reconnect` fields are removed.
  - `Hand` can be moved but no longer copied. Pass it by reference or move it.
- Hand model
  - Every public array is a `std::vector` sized by the hand model, as the `HandDescription` from
    `hand.get_description()` gives it.
  - `get_state()`, `get_diagnostics()` and the kinematics functions write into an object the caller
    passes. Build it once, as in `HandState state(hand.get_description())`.
  - The count constants such as `kActuatorCount` are removed. Read the counts from
    `HandDescription`.
  - Commands and `JointImpedanceConfig` are built from the description, as in
    `JointPositionCommand command(hand.get_description())`.
  - Tactile is read by area, as in `state.tactile[TactileArea::Index][7]`, and the palm is one area.
- Connection
  - `connect()` waits up to 10 s for every hand frame, and for the tactile frames too under the
    `Safe` or `StrictSafe` tactile policy.
  - A hand frame silent for 100 ms, or the status frame for 500 ms, faults the hand with E403, even
    while tactile frames arrive.
- Lifecycle
  - `HandLifecycle::Stopped` is removed. `stop()` and a failed `run()` or `home()` return to
    `Connected`.
  - `Hand::reconnect()` is removed. `Hand::clear_fault()` leaves `Faulted`, and homing is needed
    again after it.
  - `Hand::start_homing()` and `Hand::is_homing()` are removed. Call `home()`.
  - `run()`, `home()`, `connect()` and `clear_fault()` cut short by `stop()` or `disconnect()`
    return without an exception, and E203 is removed. Read `get_lifecycle()` after the call.
- Safety
  - An actuator error stops a running hand under the default `Safe` policy, when it does not clear
    within 100 ms or is the third of a run. `LooseSafe` keeps the 0.9 behavior.
  - `run()` and `home()` refuse to start on a silent actuator, an actuator error the policy does not
    clear, or, under the `Safe` or `StrictSafe` tactile policy, a lost tactile frame.
  - Another master commanding the same hand refuses `run()` and `home()` with E307, and faults a
    hand that is sending commands with E307.
  - Homing needs every actuator outside `disabled_actuators` to enable. List a dead actuator there.
  - A program that ends abruptly stops a running hand first.
- Control
  - `run()` holds the measured pose until the first command.
  - Position targets below 1000 counts are raised to 1000, off the hard stop.
  - `Idle` is refused before homing, like every other command.
  - `ControllerConfig` is split into `JointPositionConfig` and `JointImpedanceConfig`.
- State
  - `HandState::commanded` has the fields `command_mode`, `target`, `setpoint_mode`, `setpoint` and
    `source` in place of two variants.
  - `CommandSource` has the values `None`, `Command` and `Internal`.
- Diagnostics
  - `Diagnostics` has `alert`, `comms_health`, `loop_health` and one `ActuatorHealth` per actuator,
    and `error_code` replaces `fault_code`.
- Errors and log
  - Error numbers are renumbered, and `ErrorKind` and `Exception::kind()` are removed. Branch on
    `Exception::code()` or `can_reconnect()`.
  - A lifecycle call refused in `Faulted` throws the number of the fault's cause in place of E601.
  - `set_command()`, `set_max_effort()`, `set_controller_config()`, `set_tactile_bias()` and
    `reset_tactile_bias()` return `false` for a refused call and no longer throw. The SDK logs the
    reason.
  - The log callback takes a `LogRecord`, and every run writes a log file under
    `~/.aidin_hand/log` by default.

### Added

- **`HandDescription` gives the layout of the hand model.** `Hand::get_description()` and
  `get_description(HandModel)` return the counts, the names and finger of each actuator and joint,
  the active and passive joints, the tactile areas and the received and sent frame names, and every
  public array follows its sizes and orders.
- **`HandConfig::connection_mode` chooses the frames the SDK uses.** `TactileIncluded`, the default,
  uses all of them, `TactileExcluded` ignores the tactile frames, and `TactileOnly` reads the tactile
  frames alone and refuses `run()` and `home()` with E104.
- **`HandConfig::actuator_safety_policy` and `tactile_safety_policy` set how strictly the SDK treats
  actuator errors and lost tactile frames.** Each takes `LooseSafe`, `Safe` or `StrictSafe`, and the
  comment of `SafetyPolicy` lists what each does. `actuator_safety_policy` defaults to `Safe` and
  `tactile_safety_policy` to `LooseSafe`.
- **`Hand::set_workspace_clamp()` chooses how a joint target outside the workspace is pulled in.**
  `Nearest`, the default, moves it to the nearest boundary point as before, and `PreserveFlexion`
  keeps the commanded flexion. The mode applies from the next `set_command()`, and `clamp()` takes
  the same mode.
- **`Hand::clear_fault()` leaves `Faulted`.** It reopens the link, clears the actuator errors and
  returns to `Connected`, after which homing is needed again. In `Connected` it only clears the
  actuator errors, and the homing stays.
- **`Hand::get_lifecycle()` returns the observed lifecycle, and `Hand::get_hand_info()` returns a
  `HandInfo`.** The `serial_number`, `firmware_version` and `hand_model` of `HandInfo` stay empty
  until the hand reports them. `connect()` refuses a hand that reports a model other than
  `HandConfig::hand_model` with E111.
- **`can_reconnect()` tells whether reconnecting may fix a failure.** It is true for E3xx, E401,
  E403 and E404, takes an `Exception` or a number such as `Diagnostics::error_code`, and changes
  nothing itself.
- **`Diagnostics` shows the link, the loop and what the SDK holds against each actuator.**
  `comms_health` gives a `CommsStatus` of `Inactive`, `Ok` or `Lost` for each received frame in
  `HandDescription::receive_names` order and of `Inactive`, `Ok` or `Failed` for the sent command in
  `transmit_names` order, with the ms between the last two of them, NaN unless `Ok`.
  `actuator_health[i].issue` names an `ActuatorIssue` such as `NoResponse` or `EnableTimeout`, and
  `alert` sums everything up as `None`, `Warn` or `Error`.
- **`scripts/setup_realtime.sh` sets up the real-time permission.** Run
  `sudo scripts/setup_realtime.sh` once, log in again, and check with
  `scripts/setup_realtime.sh --check`. Without the permission the control and communication loop
  runs at normal priority, and the frames queue in the adapter when another program uses the CPU.

- **A fault and a failed call leave their diagnostics in the log.** The Critical line of a fault
  ends with a Diagnostics block, and a call that fails from E3xx up writes its message with the
  same block at Debug, which reaches the file and the callback.
- **A program that ends abruptly stops a running hand first.** An uncaught exception,
  `quick_exit()` and a signal the application leaves at its default action stop the hand and
  wait up to 100 ms before the program ends or stops, and `exit()` closes every open hand as the
  `HandManager` destructor does. At `connect()` the SDK installs its handler only on the signals
  still at their default action, so handle SIGINT and SIGTERM in the application to close the hand
  the normal way.

  > [!IMPORTANT]
  > SIGKILL, a power cut, an unplugged CAN adapter or cable, and a debugger pausing the program
  > still leave the actuators following the last command they received.

- **`to_string()` takes a `CommandMode`, `SetpointMode`, `CommandSource`, `ConnectionMode`,
  `SafetyPolicy`, `WorkspaceClamp`, `Alert`, `ActuatorIssue`, `Finger` or `TactileArea` value.** It returns the enumerator name for logs, and for `ConnectionMode`,
  `SafetyPolicy` and `WorkspaceClamp` a lowercase name such as `"tactile_excluded"`, for launch
  arguments and settings.

### Changed

- **Breaking: every public array is a `std::vector` sized by the hand model.** This covers
  `ActuatorState`, `JointState`, the command targets, `JointImpedanceConfig::stiffness`,
  `set_max_effort()`, `get_max_effort()` and the kinematics functions. An array of the wrong length
  throws E109 before the lifecycle check, and the previous value stays.
- **Breaking: `Hand::get_state()`, `Hand::get_diagnostics()` and the kinematics functions write into
  an object the caller passes.** `hand.get_state(state)` replaces `state = hand.get_state()`, and
  `fk_actuator_to_joint(hand_model, encoder, joint)` replaces the call that returned `joint`. Build
  the object once, as in `HandState state(hand.get_description())`, and pass it on every read, after
  which these calls allocate nothing.
- **Breaking: commands and `JointImpedanceConfig` are built from the description.**
  `JointPositionCommand command(hand.get_description())` holds zeros of the right length, and a
  command or config made without the description no longer compiles. `clamp()` takes the
  description too, and `get_joint_impedance_config()` returns the current config to change.
- **Breaking: tactile is read by area.** `state.tactile[TactileArea::Index][7]` or
  `state.tactile[Finger::Index][7]` replaces `tactile.fingers[1][7]`, and `TactileArea::Palm` holds
  the 58 palm taxels in place of `tactile.palm`. An area the hand lacks reads empty, and an index
  past an area throws E110.
- **Breaking: `HandLifecycle` has four states, and `Stopped` is removed.** `stop()` returns to
  `Connected` once the actuators confirm the stop, and a failed `run()` or `home()` returns
  there too. A stop not confirmed within 1 s faults the hand with E505, or E402 when the link failed.
  `Faulted` is now 3, so replace `Stopped` with `Connected` in code that compares the lifecycle.
- **Breaking: `home()` cut short by `stop()` or `disconnect()` from another thread returns without an
  exception.** So do `run()`, `connect()` and `clear_fault()`, and E203 is removed. Read
  `get_lifecycle()` after the call where another thread may stop the hand. A stop the actuators do
  not confirm still throws E505 or E402.
- **Breaking: `connect()` waits up to 10 s for every hand frame.** The position, velocity, current and
  status frames must all come, and E401 names the frames that did not. Under the `Safe` or
  `StrictSafe` tactile policy it also waits for the eight tactile frames, which a hand without tactile
  sensors never sends, so keep the default `LooseSafe` or set `connection_mode` to `TactileExcluded`.
- **A lost hand frame faults the hand with E403, even while the tactile frames still arrive.** The
  position, velocity or current frame silent for 100 ms faults it, and the status frame silent for
  500 ms. A lost tactile frame faults a running hand only under the `StrictSafe` tactile policy, and
  is otherwise a warning in `comms_health`, `alert` and the log.
- **A command that cannot be sent for 100 ms faults the hand with E404.** A full send queue used to
  be skipped without end, and the SDK now queues at most two cycles of commands, so a stalled adapter
  shows at once. The command reads `Failed` in `comms_health.transmit_status`, and `clear_fault()`
  recovers once the bus takes frames again.
- **Each cycle sends three command frames, and the control word only while the drive state changes.**
  The homing method frame (0x115, 0x215) is no longer sent. A program reading the bus sees the control
  word only around `run()`, `home()`, `stop()` and `clear_fault()`, and the three frames 300 us apart,
  timed to the frames the hand sends.
- **Breaking: an actuator error while running stops the hand under the default `Safe` policy.**
  Each new error, and each enable lost without one, counts, and the third in a run faults the hand
  with E507. An error not cleared within 100 ms faults it with E506 whatever the count. `Safe` does
  not count an UnderVoltage and gives it 1 s, `StrictSafe` treats it as any other, and `LooseSafe`
  clears every error and carries on as 0.9 did.
- **Breaking: `run()` and `home()` check the hand before they enable it.** They refuse with E403 when a
  tactile frame is lost under a `Safe` or `StrictSafe` tactile policy, E501 when an actuator never
  reported, and E502 when an actuator reports an error the hand policy does not clear, leaving the
  hand `Connected`. `LooseSafe` clears every error on the way, `Safe` only UnderVoltage, and
  `StrictSafe` none.
- **Breaking: homing needs every actuator outside `HandConfig::disabled_actuators` to enable.**
  Homing used to leave out an actuator that did not respond, so list a dead actuator in
  `disabled_actuators`. A failed homing names its step, such as `(1/6) Enable`, in the E504 message
  and marks the actuators that failed in `issue`.
- **`run()` holds the measured pose until the first command.** The first run after `connect()` used
  to start torque-free.
- **Position targets below 1000 counts are raised to 1000.** This applies to the targets of an
  `ActuatorPositionCommand` and to the counts a `JointPositionCommand` asks for, the same 1000 the
  hand holds at after homing. A joint target of 0 rad, which is count 0, now stops just short of the
  hard stop instead of pressing on it.
- **Breaking: `set_command()` refuses `Idle` before homing, like every other command.** It returns
  false with E205 until `homing_state` is `Succeeded`. Call `stop()` to release the actuators before
  homing.
- **Breaking: `ControllerConfig` is split into `JointPositionConfig` and `JointImpedanceConfig`.**
  `set_controller_config()` takes either, and `get_joint_position_config()` and
  `get_joint_impedance_config()` replace `get_controller_config()`. The fields keep their names, and
  E106 is `kJointPositionConfigInvalid`.
- **Breaking: `HandState::commanded` holds the command and the value sent to each actuator in five
  fields.** `command_mode` and `target` replace the `ControllerCommand` variant, and
  `setpoint_mode`, a new `SetpointMode`, and `setpoint` replace the `ControllerOutput` variant.
  `target` holds one value per active joint or actuator of the command, in its unit, and none for
  `Idle`, and `setpoint` one per actuator in encoder counts or 0.1% of rated current. Both are NaN
  when `source` is not `CommandSource::Command`, so check `source` first.
- **Breaking: `CommandSource` tells only whether the received command or the SDK controls the
  hand.** The field is `source` in place of `selected_source`, `Command` replaces `Controller`, and
  a stop, homing and the hold after `run()` all read `Internal`.
  Replace `QuickStop` and `Homing` with `Internal`, and read `lifecycle` and `homing_state` from
  `Diagnostics` when the reason matters.
- **Breaking: `Diagnostics` is reorganized.** `error_code` replaces `fault_code`,
  `rejected_command_count` replaces `nan_command_count`, and `loop_health` holds `cycles`,
  `deadline_misses`, `period_ms` and `compute_ms` in place of `control_cycles`, `deadline_misses`,
  `last_period_ms` and `last_compute_ms`, `period_ms` being the mean over the last second.
  `actuator_health` holds one `ActuatorHealth` per actuator, each with `enabled`, `issue` and
  `actuator_error_code`, in place of two arrays, and `ActuatorFault` is renamed `ActuatorErrorCode`
  and moves to `diagnostics.hpp`.
- **Breaking: error numbers are renumbered by where to look for the cause.** 1 is the arguments, 2
  the call order, 3 the PC's CAN setup, 4 the link, 5 the actuators, 6 the SDK control loop and 9
  unexpected. Update the code that compares numbers with the table below.

  > [!IMPORTANT]
  > | 0.9 | 1.0 | Name in 1.0 |
  > |---|---|---|
  > | 104 | 105 | `kMaxEffortInvalid` |
  > | 105 | 106 | `kJointPositionConfigInvalid`, was `kPositionControllerInvalid` |
  > | 106 | 107 | `kImpedanceStiffnessInvalid` |
  > | 107 | 108 | `kImpedanceCutoffInvalid` |
  > | 206 | 206 | `kHandRunning`, was `kNotFaulted`, for `clear_fault()` while running |
  > | 403 | 402 | `kStopUnconfirmed`, was `kQuickStopUnconfirmed` |
  > | 404 | 403 | `kReceiveLost` |
  > | 405 | 404 | `kTransmitFailed` |
  > | 501 | 503 | `kEnableTimeout` |
  > | 502 | 504 | `kHomingFailed` |
  > | 503 | 505 | `kStopTimeout`, was `kQuickStopTimeout` |
  > | 701 | 601 | `kThreadStartFailed` |
  > | 702 | 602 | `kControlLoopTerminated` |
  > | 902 | 902 | `kInternalError`, was `kInternalState` |
  >
  > New are 104 `kTactileOnly`, 109 `kArrayLengthInvalid`, 110 `kTaxelIndexInvalid`, 111
  > `kHandModelMismatch`, 112 `kCommandValueInvalid`, 113 `kWorkspaceClampInvalid`, 501 `kNoResponse`,
  > 502 `kErrorReported`, 506 `kErrorClearFailed` and 507 `kErrorLimitReached`.
  > Removed are 203 `kHomingInterrupted`, 402 `kLinkFailed`, 406 `kAutoReconnectTimeout`, 504
  > `kActuatorFault`, 601 `kHandFaulted` and 703 `kEventLoggingTerminated`.

- **A lifecycle call refused in `Faulted` throws the number of the fault's cause.** The message
  names it, as in `hand faulted (communication lost)`, so catch that number where the code caught
  E601. The `set_*()` calls return `false` instead, and `Diagnostics::error_code` holds the number.
- **Breaking: `set_command()`, `set_max_effort()`, `set_controller_config()`, `set_tactile_bias()`
  and `reset_tactile_bias()` return `bool` and never throw.** `false` means the call was refused
  and what was set before stays, as for a command before homing or in `Faulted`. Remove the `try`
  around them and check the result where a refusal matters. The SDK logs the reason, once for each
  reason and then at most every 10 s with the count left out. A command with a NaN or Inf target,
  or an actuator position target outside int32, also returns `false`, with E112 in the log.
- **Breaking: the log callback takes a `LogRecord`.** `LogCallback` is
  `std::function<void(const LogRecord&)>`, with `level`, `time`, `logger`, `code` and the `message`
  without the `[left] [E404] ` prefix, and `time` is when the line happened, the cycle for a control
  loop event.
- **Breaking: `set_log_to_file()` takes a bool, and every run writes a log file by default.** The
  file is `<program>_<time>_<pid>.log` under `~/.aidin_hand/log`, or the folder
  `set_log_directory()` names, a new file starts past 1 GiB, and when the folder grows past the
  smaller of 10% of its disk and 4 GiB the oldest files of runs that have ended are removed. Call
  `set_log_to_file(false)` to write none.
- **Breaking: `Hand` can be moved but no longer copied.** Pass it by reference or move it.
- **Another master's command faults a hand that is sending commands, with E307.** This holds in
  `Running`, during homing and while stopping, so two programs or two `Hand` objects commanding one
  hand both stop. In `Connected`, `run()` and `home()` refuse with E307 while that command keeps
  arriving. End the other master, then call `clear_fault()` on a faulted hand.
- **The values of the public enums are fixed.** Each enumerator has an explicit number that later
  releases keep, so a value stored as an integer reads the same across 1.x.

### Removed

- **Breaking: the count constants `kActuatorCount`, `kJointCount`, `kActiveJointCount`,
  `kPassiveJointCount`, `kTaskCount`, `kOrientedTaskCount`, `kFingerCount`,
  `kTactileTaxelsPerFinger`, `kPalmTactileCount`, `kPalm1UpperCount`, `kPalm1LowerCount` and
  `kPalm2Count` are removed.** Read the counts from `HandDescription`, such as
  `hand.get_description().actuator_count`.
- **Breaking: `Hand::start_homing()` and `Hand::is_homing()` are removed.** Call `home()`, from a
  thread of its own where the caller must not wait, and read `Diagnostics::homing_state` for the
  progress.
- **Breaking: `Hand::reconnect()` and the `auto_reconnect`, `auto_reconnect_timeout_ms` and
  `auto_reconnect_home` fields of `HandConfig` are removed.** Call `clear_fault()` or `connect()`
  again in the application, as example 17 does, and use `can_reconnect()` to decide whether to.
- **Breaking: `ErrorKind`, `Exception::kind()`, `kind_of()` and the `Exception(ErrorKind,
  std::string)` constructor are removed.** Branch on `Exception::code()` or `can_reconnect()`, and
  throw an exception type of your own for an application's own failure.
- **Breaking: `ControllerCommand`, `to_command_mode()`, `ControllerOutput`,
  `ActuatorPositionSetpoint` and `ActuatorEffortSetpoint` are removed.** Read the fields of
  `HandState::commanded` and call `Hand::get_command_mode()` instead. An application that kept
  commands in a `ControllerCommand` declares its own `std::variant` of the command structs.

### Fixed

- **`ActuatorEffortCommand::target` is described in 0.1% of rated current everywhere.** The header
  comment and the English API reference said percent. The value `1000` is 100%, as before.

## [0.9.1] - 2026-11-18

### Notable changes

- Build
  - The SDK no longer needs `libspdlog-dev`. If your application uses spdlog, install it yourself.
  - `libaidin_hand2.so` exports only the public API. Your application can link its own spdlog or
    fmt of any version.

### Changed

- **spdlog and fmt are compiled into the library.** The SDK carries spdlog 1.17.0 and the fmt
  12.1.0 it bundles in `cpp/third_party/spdlog`, so a build needs no spdlog package and
  `libaidin_hand2.so` no longer loads `libspdlog` or `libfmt` at run time. An install also places
  the license notices in `share/doc/aidin_hand2`.
- **`libaidin_hand2.so` exports only the public API.** Symbols outside the headers under
  `include/aidin_hand2/`, the bundled spdlog and fmt among them, are hidden, so they no longer clash
  with another copy in the same process.

## [0.9.0] - 2026-11-18

### Notable changes

- Build
  - Request 0.9 in `find_package` and rebuild. The soname is `libaidin_hand2.so.0.9`.
- Hand model
  - The hand model is chosen with the `HandConfig::hand_model` field (the `HandModel::Gen2` or
    `HandModel::Gen2B` value), not at build time.
  - The `AIDIN_HAND2_HAND_TYPE` build option and hand type C are removed.
  - The kinematics functions take a `HandModel` value as their first argument.
- Control
  - The `HandConfig::control_rate` field is removed.
  - The per-actuator gain fields `stiffness` and `damping` of the
    `ControllerConfig::JointImpedanceController` struct are removed.
  - The `ControllerConfig::JointImpedanceController` struct has a `stiffness` field that holds a
    value from 0 to 1 per active joint, and `filter_enabled` and `cutoff_freq` fields for its target.
  - The `Hand::get_max_effort()` and `Hand::get_controller_config()` functions are added. They
    return the max effort and the controller config in effect.
- State
  - The `velocity_rad_s` and `effort_Nm` fields are added to each joint of the `HandState::joints`
    field.
  - The `max_effort_pct` field of the `CommandedState` struct is removed. Read
    `Hand::get_max_effort()` instead.
- Errors and log
  - The `ErrorCode` enum is renamed `ErrorKind`, and `Exception::code()`, which returned it, is now
    `Exception::kind()`.
  - `Exception::code()` now returns the error number, such as 401, which `what()` shows as `[E401]`.
  - The `ErrorKind::HandFaulted` value is added. A call refused in the `Faulted` state throws with
    this kind, and the cause is in the `Diagnostics::fault_code` field.
  - The SDK no longer logs the exceptions it throws. Record `what()` in your application.

### Added

- **`HandModel` names the hand: `Gen2` or `Gen2B`.** `parse_hand_model()` reads `"gen2"` and
  `"gen2b"` in any letter case and `to_string(HandModel)` writes them back, so a launch argument or
  a settings file carries the same word everywhere. Both are in `types/description.hpp`.

- **`HandState::joints` carries `velocity_rad_s` and `effort_Nm` next to `position_rad`.** The
  control loop fills them every cycle for the 21 joints. The effort is the joint torque estimated
  from the motor current without transmission losses or friction, so it can differ from the actual
  joint torque. The passive joint4 has a velocity and a NaN effort.

- **`Hand::get_max_effort()` and `Hand::get_controller_config()` return the settings in effect.**
  The control loop uses them from the next cycle on, and the max effort is the value after
  `set_max_effort()` clipped it to [0, 2000]. Before any set they return the defaults, 1000 for
  every actuator and `ControllerConfig{}`. An application no longer keeps its own copy of what it
  set.

- **`connect()` logs a Connection Info block with the setup a run used.** It lists the hand, the
  interface, how the control loop is scheduled, whether its memory is locked, the actuator count and
  the SDK version. When `SCHED_FIFO` or the memory lock cannot be applied, the `scheduler` and
  `memory` rows show it instead of the warnings of 0.8.

- **`Diagnostics::fault_code` says what put the hand in `Faulted`.** It holds 404, 405 or 702 while
  the `lifecycle` value is `Faulted` and 0 otherwise, and goes back to 0 when `reconnect()` or the
  automatic reconnect succeeds. A program that watches the lifecycle reads the cause here instead of
  making a call that throws.

- **The error codes are public constants in `types/error_codes.hpp`.** Compare `error.code()` with
  `error_code::kNotHomed` instead of 205. `aidin_hand2.hpp` includes the header.

- **`Exception(HandSide, code, message)` builds an exception whose `what()` starts with the hand and
  the number, as the SDK's own do.**

### Changed

- **Breaking: the hand model is a `HandConfig` field, not a build option.** `HandConfig(interface_name,
  hand_side, hand_model)` takes `HandModel::Gen2` or `HandModel::Gen2B`, and the conversion functions
  `fk_actuator_to_joint()`, `fk_actuator_to_task()`, `ik_joint_to_actuator()`, `ik_task_to_joint()`
  and `ik_oriented_task_to_joint()` take the `HandModel` as their first argument. Drop
  `-DAIDIN_HAND2_HAND_TYPE` from your build: one build carries both models, and a build directory
  that still holds the option configures with a warning.

- **Breaking: the joint impedance controller takes a stiffness from 0 to 1 per active joint, and
  `ControllerConfig::JointImpedanceController` changed shape.** The per-actuator `stiffness` and
  `damping` gains are removed. `stiffness` is now 16 values from 0 to 1, one per active joint in the
  order of `JointImpedanceCommand::target`, where 1 is the joint's measured hard stiffness and the
  SDK sets the damping to match. A value means the same stiffness in every pose. The default is 0.8,
  and `set_controller_config()` rejects a value above 1. The target passes the joint position
  controller's low-pass (`filter_enabled` and `cutoff_freq`, on at 10 Hz by default). On a `Gen2B`
  hand the hard stiffness of thumb j1 and j2 is an estimate, a quarter of `Gen2`'s, until that hand
  is measured.

- **Breaking: encoder count 0 is the hard stop.** Actuator positions read 1000 counts higher than in
  0.8 at the same pose. After homing the robot hand holds 1000 counts off the stop, where the joint
  angles are a fraction of a degree rather than 0. Add 1000 to stored `ActuatorPositionCommand`
  targets.

- **Breaking: every SDK error carries a number, and `ErrorCode` is now `ErrorKind`.**
  `Exception::code()` returns the number, such as 401, and `Exception::kind()` returns what `code()`
  used to, so code that branches on the category reads `kind()`. The hundreds digit is the kind, and
  [Error messages](docs/en/15_error_messages.md) gives the cause and the remedy under each number.
  `Exception(ErrorKind, message)` still builds an application's own exception, with code 0. With
  `using namespace std`, `to_string(error.code())` still compiles and now prints the number instead
  of the category.

- **Breaking: a call refused in `Faulted` throws with the new kind `HandFaulted`.** In 0.8 it threw
  `CommunicationLost` or `ControlLoopFault`, the same kinds that calls failing on their own throw.
  Code that caught those to call `reconnect()` checks `HandFaulted` instead. The cause is in
  `Diagnostics::fault_code` and in the message, as in `hand faulted (E404 communication lost)`.

- **The SDK no longer writes the exceptions it throws to the log.** Record `what()` in your catch
  block. The log keeps what no call reports: the realtime events, the quick stop of `destroy()`,
  warnings and the Connection Info block.

- **Error messages and log lines have a new format.** The `what()` of a failed call reads
  `[<side>] [E<code>] cannot <action>: <reason> (<detail>)` and a log event
  `[<side>] [E<code>] <event> (<detail>)`, so every exception and log line about one hand starts
  with `[left]` or `[right]`. The remedies that followed ` — ` in 0.8 are in
  [Error messages](docs/en/15_error_messages.md) under each number. Branch on `code()` or `kind()`,
  not on the text.

- **After a communication fault the SDK sends nothing, not even a quick stop.** Frames sent with no
  node to acknowledge them wait in the CAN adapter's queue and reach the robot hand when its bus
  comes back. A control loop failure still sends the quick stop.

### Removed

- **Hand type C.** Its kinematics and its workspace clamp are no longer in the SDK. 0.8.0 is the
  last release for a type C hand.

- **Breaking: `HandConfig::control_rate`.** The control loop runs at a fixed 500 Hz, the rate the
  robot hand sends its state at. Remove the field from your config.

- **Breaking: `CommandedState::max_effort_pct`.** The max effort is a setting like
  `ControllerConfig` rather than part of the command path, and `Hand::get_max_effort()` returns it.
  Replace `state.commanded.max_effort_pct` with `hand.get_max_effort()`, which also shows a new max
  effort right after `set_max_effort()`, where the field lagged a cycle.

- **The SDK no longer brings a down CAN interface up.** `connect()` on a down interface fails with
  E305, `CAN interface '<name>' is down`. In 0.8 a process with `CAP_NET_ADMIN`, such as one run as
  root, had the interface brought up for it. Bring the interface up as
  [CAN-FD setup](docs/en/05_can_fd_setup.md) shows before `connect()`; the bitrates there are the
  ones the SDK used to set.

### Fixed

- **`run()` reports a fault during its enable wait as that fault.** A control loop that terminated
  was reported as a `HardwareFault` timeout of the drives, and a failing CAN TX as a lost RX.

- **A refused `home()` leaves `homing_state` as it was.** When `home()` could not request control,
  for example with communication lost, `homing_state` stayed `InProgress` until the next
  `reconnect()`.

- **`home()` no longer reports a failure while homing goes on.** It could report that homing did
  not complete while the robot hand kept homing, and a command sent right after `home()` could be
  replaced by the hold command.

- **An application under a memlock limit no longer aborts with `bad_alloc` once a hand connects.**
  The control loop locks only its own memory instead of the whole process, and the `memory` row of
  Connection Info shows whether it could. An application that wants the whole process locked calls
  `mlockall()` itself.

## [0.8.0] - 2026-10-07

Tactile readings are `int32`, and the SDK takes a tactile bias, so the difference from the
no-contact values comes straight out of `get_state()`. `HandState` changes size: request 0.8 and
rebuild. Homing pushes with 80% of rated current, and the SDK no longer sets `restart-ms`.

### Added

- **`Hand::set_tactile_bias()` takes the current tactile values as zero.** Until now every
  application averaged its own no-contact values and subtracted them, as `15_tactile.cpp` did. After
  the call, the `tactile` field of `HandState` holds each taxel's difference from the bias, negative
  included, and `Hand::reset_tactile_bias()` brings the raw values back. `Hand::get_tactile_bias()` returns
  the values being subtracted. The bias comes from one cycle, stays until it is reset, and survives
  `reconnect()` and `disconnect()`. Both calls need `Connected`, `Running` or `Stopped`, return at
  once like `set_command()`, and take effect from the next cycle, which the log records as a
  `tactile bias set` or `tactile bias reset` line. `15_tactile.cpp` now uses them.

### Changed

- **Breaking: request the new minor version and rebuild.** Use
  `find_package(aidin_hand2 0.8 REQUIRED)`. A 0.7 consumer stops at configure time, and the soname
  moves to `libaidin_hand2.so.0.8`, so a binary that was not rebuilt fails to load instead of
  reading a `HandState` of the wrong size.

- **Breaking: `TactileState` holds its readings as `std::int32_t` instead of `std::uint16_t`.**
  The values are still the raw sensor readings. A reading is used as a difference from
  a baseline, and that difference has to go negative. C++ already promotes `uint16_t` to `int`
  before subtracting, but a numpy `uint16` array or a ROS 2 `uint16[]` field turns `100 - 200` into
  `65436` without an error, so the type changes at the source and every binding and message
  carries a signed value. `HandState` grows from 1032 to 1320 bytes: rebuild every consumer. Code
  that assigns a tactile array to a `std::array<std::uint16_t, N>` no longer compiles; change the
  element type to `std::int32_t`.

- **The SDK no longer sets `restart-ms` on a CAN interface, because some adapters do not support it.**

- **Homing preload is 80% of rated current instead of 60%.**

## [0.7.1] - 2026-10-06

The workspace clamp follows the hand after its mechanical design change, for hand types A and B,
and type C keeps the clamp of 0.7.0. The public API and the soname stay as they were, so
reinstalling the library is enough: a 0.7.0 consumer picks the new limits up without a rebuild.

### Changed

- **The workspace clamp follows the workspace of the new mechanical design, for hand types A and
  B.** The workspace was measured again after the mechanical design change, and the clamp limits
  now match it. A `JointPositionCommand` or `JointImpedanceCommand` target that passed before can
  now be clamped. The ranges are in the workspace limits document. Type C keeps the limits of
  0.7.0: the measurement was made on a type A hand, and type C does not share its linkage.

## [0.7.0] - 2026-09-22

`HandState` carries every observation at the width the wire delivers it, which takes the struct from
2448 bytes to 1032, and the two joint fields that nothing ever filled are gone. Request 0.7 and
rebuild. The part to watch is quiet: arithmetic on a reading now follows integer rules, so a
division that used to produce a fraction truncates and no compiler reports it.

### Changed

- **Breaking: request the new minor version and rebuild.** Use
  `find_package(aidin_hand2 0.7 REQUIRED)`. The compatibility policy is `SameMinorVersion`, so a
  0.6 consumer stops at configure time, and the soname moves to `libaidin_hand2.so.0.7`, so a
  binary that was not rebuilt fails to load. `HandState` changed size, and a consumer that keeps
  the old layout would overrun its own return slot.

- **Breaking: `HandState` carries its readings at the width the wire carries them.**
  `TactileState` is `std::uint16_t`, and `ActuatorState` holds `std::int32_t` position and
  velocity with `std::int16_t` current. The SDK converts none of these values, so `double` added
  no precision while it added 1416 bytes: the struct was 2448 and is now 1032. `JointState`
  stays `double`, because forward kinematics computes it rather than reading it.

  > [!IMPORTANT]
  > Arithmetic on a reading now follows integer rules. Dividing one to take an average truncates
  > instead of producing a fraction, and a compiler reports nothing, because assigning an `int` to
  > a `double` is ordinary code. Cast before dividing:
  >
  > ```cpp
  > baseline[t] += static_cast<double>(state.tactile.palm[t]) / kSamples;
  > ```
  >
  > `printf` needs its format changed too: `%d` for the actuator fields and the taxels, not `%f`.
  > `15_tactile.cpp` and `14_read_state.cpp` show both corrections in place.

### Removed

- **Breaking: `JointState::velocity_rad_s` and `JointState::effort_Nm` are gone.** Nothing in the
  SDK ever wrote them, so every consumer that read them received zeros and could not tell that
  apart from a joint at rest. Use `ActuatorState::velocity_rpm`, which the drives actually report.
  Joint-space velocity returns when the Jacobian lands.

## [0.6.0] - 2026-09-18

The build selects a hand type, the constants that convert encoder counts for types A and B are
re-derived so a homed hand reads zero at every joint, and the kinematics library is absorbed into
`libaidin_hand2.so`. The minor version moves with those constants: request 0.6, rebuild, and
re-record any joint pose you stored from an earlier release.

### Added

- **`21_motion_sequence` plays a recorded motion through the joint position controller.** The
  examples stopped at one command per run, so none of them showed how to feed a stream of targets
  at the control rate. This one interpolates between keyframes and swings every finger through
  most of its range.

### Changed

- **Breaking: request the new minor version and rebuild.** Use
  `find_package(aidin_hand2 0.6 REQUIRED)`. The compatibility policy is `SameMinorVersion`, so a
  0.5 consumer stops at configure time, and the soname moves to `libaidin_hand2.so.0.6`, so a
  binary that was not rebuilt fails to load. Both boundaries are there because this release
  re-derives the constants that turn encoder counts into joint angles: the four signatures the
  library exports are unchanged, but what they compute is not, and a mismatch that loaded
  silently would drive the hand to the wrong pose.

- **Hand types A and B match the thumb they ship with, and every joint reads 0 at the homed
  pose.** Type A drives its thumb d1 and d2 screws through a 1 mm lead, both types carry new link
  lengths, and the constants that turn encoder counts into joint angles were re-derived from that
  hardware. Each calibrated offset is the angle the equations give at encoder 0, which is what
  makes a homed hand report zero across all 21 joints. A joint angle recorded from an earlier
  release maps to different encoder counts, so re-record any pose you had stored. Type C is
  unchanged.

- **The build selects a hand type instead of a thumb screw lead.** `-DAIDIN_HAND2_HAND_TYPE=a`,
  `b` or `c` replaces `-DAIDIN_HAND2_THUMB_LEAD=1mm|2mm`, and `a` is the default. AIDIN tells you
  the type when it delivers the robot hand. A build command that still passes the old option
  stops at configure time with a message naming the new one.

- **The kinematics library is absorbed into `libaidin_hand2.so`.** It arrives as a static archive
  and is linked in, so the SDK installs one library rather than two and a consumer links one
  name. The public C++ API does not change, so beyond the version it requests a consumer's
  CMakeLists.txt stays as it was.

  > [!NOTE]
  > A private implementation detail was being installed into a shared directory, which is how
  > a 0.5.0 library and a 0.5.1 one came to sit in one process. Naming the file after the
  > release, in 0.5.2, treated the symptom. Not installing it at all removes the situation.

- **The examples are easier to read while they run.** Every example prefixes its own lines with
  `[example]`, which used to be indistinguishable from the SDK's log lines on a shared terminal;
  `03_lifecycle_walkthrough` tags the SDK lines it relays as `[aidin_hand2]`, takes single
  keypresses without Enter and pins its status block to the bottom of the terminal; and
  `04_homing` prints all 16 actuator counts on either side of `home()`, aligned in two rows.

### Removed

- **`libaidin_hand2_kinematics.so` is no longer installed.** Nothing linked it by name — it was
  reached through `libaidin_hand2.so` — so a rebuild needs no change. Remove the file left behind
  by 0.5.2 and older; section 5 of Build & install says how.

## [0.5.2] - 2026-09-10

Both thumb hardware generations are supported from one release, and the prebuilt kinematics
library is named after the SDK release so a library from one release can no longer satisfy another.

### Added

- **Support for the 2 mm thumb ball screw lead, alongside the 1 mm one.** Configure with
  `-DAIDIN_HAND2_THUMB_LEAD=2mm` for the earlier hardware; 1 mm stays the default. Both libraries
  ship, and their sonames differ, so a build for one hardware generation cannot load the other's
  kinematics. 0.5.1 told owners of the 2 mm hardware to stay on 0.5.0, which meant giving up every
  later fix; this replaces that with a build option.

### Changed

- **Breaking: `libaidin_hand2_kinematics.so.<SDK version>` replaces
  `libaidin_hand2_kinematics.so.1`.** Relink against this release; a consumer built against 0.5.1
  looks for a file name this release does not ship.
- **The kinematics library no longer carries a version of its own.** Its two numbers are gone and
  the file name comes from the project version, so there is one version to reason about.

> [!IMPORTANT]
> The old name made a silent mismatch possible, and it happened. What the library exports is four
> signatures that have never changed, but what it means is a set of calibration constants, and
> 0.5.1 halved the lead of two thumb screws. Under the fixed name a 0.5.0 library satisfied a
> 0.5.1 consumer, so those two actuators converted at half the counts per millimetre with no
> diagnostic of any kind. Installing two releases into different prefixes — `/usr/local` and
> `~/.local`, say — was enough to trigger it. A mismatch now fails to load and names the file it
> wanted.

- **Installing into a second prefix now carries a warning.** Build & install offered
  `--prefix <prefix>` as the way to avoid `sudo` without saying that an SDK left behind in an
  earlier prefix stays reachable, which is what let the mismatch above happen. Remove the earlier
  one when you move.
- **Build & install separates the two install paths and documents how to uninstall.** Section 3
  interleaved the `/usr/local` steps with the user-prefix steps paragraph by paragraph, so a
  reader following it in order had to keep filtering out the half that did not apply. It is now
  3.1 and 3.2, one of which you follow, and the new section 5 removes what was installed.

## [0.5.1] - 2026-09-10

The thumb's d1 and d2 screws changed from a 2 mm lead to a 1 mm one, so the kinematics converts
those two actuators at twice the count per millimetre. arm64 becomes a shipped architecture in the
same release. The public API is unchanged.

### Added

- **arm64 is a shipped architecture.** `cpp/prebuilt/aarch64/libaidin_hand2_kinematics.so.1`
  travels with the tree, so an arm64 host configures and builds the same way an x86_64 one does.
  Until now `find_package` stopped on arm64 with a message naming the architectures on offer.
- **CI covers both architectures.** Build and unit tests run on Ubuntu 22.04 and 24.04 for x86_64
  and arm64, and the unit tests run again under ThreadSanitizer. The kernel-side behaviour —
  CAN-FD, PREEMPT_RT and the 500 Hz loop — still needs the device and is verified there.

### Changed

- **The thumb d1 and d2 actuators convert at 16384 counts per mm** instead of 8192, because their
  screws now have a 1 mm lead. Thumb d0 and d3 and all twelve long finger actuators keep the 2 mm
  lead and its 8192. A joint target therefore produces different encoder counts for those two
  actuators than 0.5.0 did, and the same counts read back as different joint angles.
- **The prebuilt kinematics library is version 1.1.0.** The soname stays 1, because the four
  declarations it exports did not change, so it drops in without relinking `libaidin_hand2`.

> [!IMPORTANT]
> The default build is for a hand whose two thumb ball screws have a 1 mm lead. For the 2 mm
> hardware, configure with `-DAIDIN_HAND2_THUMB_LEAD=2mm`; see
> [2. Build](docs/en/06_sdk_build_and_install.md#2-build). Building for the wrong one moves those
> two actuators twice or half as far as asked.

### Fixed

- **The `CPR` constant is documented as counts per millimetre of screw travel, not counts per
  motor revolution.** One motor revolution is 1024 counts and the lead is what turns that into a
  distance, which is exactly what this release changes. An example comment stated the old reading.

## 0.5.0 - 2026-09-10

This release makes the lifecycle report what the hand actually did rather than what was asked of
it. Several calls that used to return early now block until the drives confirm, so a call that
succeeds means the hardware got there. Read the Changed entries marked **Breaking** before
upgrading.

### Added

- **Prebuilt kinematics.** The kinematics core now arrives as
  `cpp/prebuilt/<arch>/libaidin_hand2_kinematics.so.1` instead of being compiled from source, so
  the equations and the hand geometry constants stay out of the distributed tree.
  The library exports only the four functions that `hand_kinematics_core.hpp` declares, and
  `BUILD-INFO` records the commit each library was built from. The soname is fixed at 1, so a
  rebuilt library drops in without relinking `libaidin_hand2`.
- **Eigen is no longer a dependency.** It is compiled into the prebuilt kinematics library.
- **ABI lock test.** `cpp/tests/abi/abi_lock_test.cpp` fails when a public type changes size or
  layout — the change that would silently break a consumer linking a prebuilt library.
- **The examples are rewritten to follow the C++ guide chapter by chapter.** `cpp/examples/` holds
  21 numbered files in the guide's chapter order, and a chapter with several subjects gets several
  files — one per controller in chapter 4 and one per command type in chapter 5. Each file is
  self-contained with no shared helpers, prints what it demonstrates to the terminal, and handles
  `SIGINT`, so Ctrl-C leaves the loop and the destructor confirms the quick stop and disconnects.
  `03_lifecycle_walkthrough.cpp` offers every transition call from every state behind a number key
  and refreshes the state line while it waits, so the refusals and a fault arriving on its own are
  as visible as the transitions. The four recovery-pattern files — `18_self_managed.cpp`,
  `19_external_server.cpp` with `19_external_client.cpp`, and `20_exit_on_failure.cpp` — mirror the
  three structures in [9.3 Recovery patterns](docs/en/07_cpp_usage_guide.md#93-recovery-patterns).
  `basic_control.cpp` is unchanged and stays the check that
  [SDK build & install](docs/en/06_sdk_build_and_install.md) walks through.
- **Apache License 2.0.** `LICENSE` carries the text and `NOTICE` the attribution that downstream
  distributions must keep. `THIRD_PARTY_NOTICES.md` lists every third-party component with its
  license and source, and `licenses/` holds the full texts. Public headers and examples carry an
  SPDX identifier.

- **Every chapter of the C++ guide ends with the examples that run it.** The introduction says
  where the executables are built and what the two arguments are, and each chapter closes with the
  files for that chapter and what each one prints.
### Changed

- **Breaking: request the new minor version.** Use `find_package(aidin_hand2 0.5 REQUIRED)`. The
  compatibility policy is `SameMinorVersion`, so a 0.4 consumer no longer configures against 0.5.
- **Breaking: `Diagnostics::lifecycle` reports an observation, not a request.** `stop()` no longer
  becomes `Stopped` before the drives confirm the quick stop, and `run()` no longer becomes
  `Running` before they confirm the enable. A `stop()` that threw therefore leaves the lifecycle
  `Running`, which means the actuators may still hold the last command.
- **Breaking: `run()` blocks until the drives report Operation Enabled**, up to 4000 ms, and throws
  `HardwareFault` or `CommunicationLost` when they do not. It used to return as soon as the request
  was recorded.
- **Breaking: `reconnect()` is allowed only in `Faulted`.** It used to be allowed in `Connected`
  and `Stopped` as well, where it silently rebuilt a healthy link. Use `disconnect()` and
  `connect()` to rebuild a link that is not faulted.
- **Breaking: `set_command()` no longer throws on a non-finite or out-of-range value.** The command
  is dropped, the previous one keeps going out, `Diagnostics::nan_command_count` increments and a
  warning is logged. Detect it through that counter rather than through a `try`/`catch`. Validation
  still throws from the setup calls — the `HandConfig` constructor, `create()`,
  `set_controller_config()` and `set_max_effort()`.
- **`disconnect()` no longer closes the socket while a stop is unconfirmed.** The remedy for
  `drives did not reach quick stop within 500 ms` is now powering the robot hand off, or
  `destroy()`, which disconnects anyway and logs it.
- **`stop()` and `disconnect()` re-verify on every call.** Calling either again after an
  unconfirmed stop used to succeed without checking anything, because the lifecycle already said
  `Stopped`.
- **`disconnect()` clears the stored command.** `set_command()` is accepted only in `Running`, so a
  command left over from before a disconnect could never apply, yet it stayed visible in
  `Diagnostics` and was re-sent on the next `run()`. `reconnect()` and homing already cleared it.
- **`set_controller_config()` survives a reconnect.** A `RealtimeBuffer` hands a value over once
  and every `connect()` starts an RT thread from the defaults, so a config set before the link
  dropped was silently replaced once the hand came back. `connect()` now republishes the staged
  config and the staged command with it.
- **A transition call asked for the state it already holds no longer fails.** `connect()` in
  `Connected` and `disconnect()` in `Disconnected` join `run()` in `Running` and `stop()` in
  `Stopped` as no-ops that log what they skipped. `reconnect()` stays restricted to `Faulted`, so a
  fault cannot be cleared without its cause being seen.
- **Homing leaves the enable stage as soon as the actuators answer.** It used to wait out the full
  4000 ms time limit before deciding, because the decision was made only at the timeout. The time
  limit is now reached only when an actuator never answers and has to be left out, so a healthy
  hand homes faster. The failure path is unchanged: when nothing answers, every actuator is
  reported as the cause and `EnableTimeout` is raised.
- **The file sink keeps 300 MiB instead of 20 MiB** — 50 MiB per file and five rotated files, up
  from 5 MiB and three. A repeating communication or actuator fault writes about 200 KiB/s, which
  used to cycle through the whole budget in under two minutes and left too little to analyse an
  incident afterwards.
- **`JointPositionController` defaults changed:** `cutoff_freq` is `10.0` Hz instead of `50.0`, and
  `deadband` is `0.000873` rad instead of `0.0`. The old defaults let input noise cross the
  backlash band repeatedly.
- **The C++ guide is reorganized around what you configure and when.** Control settings and
  commands are separate chapters, `HandState` and `Diagnostics` each have their own, and error
  handling ends with three recovery patterns that the new examples mirror. The lifecycle diagram is
  replaced.
- **The API reference is split into one file per header** under `08_cpp_api_reference/`, with an
  index that lists every public function and type by the file that declares it. Both languages
  changed; the single-file version is gone.
- **The rejection message for `connect()` in `Running` or `Stopped` pointed at a dead end.** It
  read `already connected — use reconnect() to rebuild`, but `reconnect()` is allowed only in
  `Faulted`. It now reads `already connected — call disconnect() first to rebuild the link`.

### Fixed

- **The English documentation is synchronized with the Korean.** Chapter structure, section
  numbers, tables and symbol links now match across `07`, `08`, `09` and `15`. Eight API reference
  entries regained notes that were shorter than the Korean, and three error messages in `15` were
  stale — one wording differed from `hand_core.cpp` and two were missing.
- **Terminology is fixed in both languages.** The realtime loop is the *control and communication
  loop*, the hardware is the *robot hand*, and *communication* replaces *link* — which now appears
  only for the Linux `ip link` command and for static linking.
- **Actuator and joint indices are documented consistently:** the thumb runs 0–3 and each long
  finger 1–3. Six places numbered long fingers from 0.
- **Header comments that disagreed with the implementation are corrected**, and the documentation
  scope is settled: `start_homing()`, `is_homing()` and the three unused kinematics functions stay
  out of the reference on purpose.

## 0.4.0 - 2026-08-26

### Added

- `ControllerConfig` in `types/config.hpp`, with the nested
  `ControllerConfig::JointPositionController` (`filter_enabled`, `cutoff_freq`, `deadband`) and
  `ControllerConfig::JointImpedanceController` (`stiffness`, `damping`).
- `void Hand::set_controller_config(const ControllerConfig&)` — callable at any time, applied from
  the next cycle. There is no create-time field on `HandConfig` and no getter.

### Changed

- JointPosition shapes a target with a trailing deadband and a 3rd-order low-pass instead of a
  speed rate limit. Re-entry still starts from the measured pose.
- Command validation covers only the targets. The finite and non-negative checks for the filter
  values and the gains moved to `set_controller_config()`.

### Removed

- `JointPositionCommand::speed_rad_s`. Bandwidth now comes from
  `ControllerConfig::JointPositionController::cutoff_freq`.
- `JointImpedanceCommand::gains`, the `ImpedanceGains` type, and the `kDefaultStiffness` /
  `kDefaultDamping` constants. Gains now come from
  `ControllerConfig::JointImpedanceController`, whose member defaults carry the same values.

## 0.3.1 - 2026-08-26

### Changed

- `run()` after `stop()` commands the observed pose once instead of leaving the
  stored command at `Idle`, so the hand holds its place until the next command.

## 0.3.0 - 2026-08-24

### Changed

- Homing runs once instead of twice, about 5 s shorter.
- Homing clears the completion bit before the hard-stop push, so the finger stays
  on the stop until the zeroing.
- Homing origin is the hard stop; the offset that keeps target 0 off it moved to
  the CAN frame boundary.
- After a successful homing the hand holds actuator position 0 instead of going
  torque-free.
- Homing settle is 2 s, and the enable, clear and trigger timeouts are 4 s.
- The stored command resets to `Idle` on `run()`, `stop()`, `reconnect()` and the
  homing trigger.
- `Diagnostics.homed` replaced by `Diagnostics.homing_state`.
- `types/hand_description.hpp` renamed to `types/description.hpp`.
- `types/hand_lifecycle.hpp` merged into `types/state.hpp`.
- `HandSide` moved from `types/config.hpp` to `types/description.hpp`.
- `ErrorCode::ControlLoopFailure` renamed to `ControlLoopFault`.

### Removed

- FK LUT tables. `init_kinematics_lut()` remains as a no-op.

### Fixed

- A failed homing no longer leaves the previous command driving the hand.
- The first command after an `Idle` interval no longer ignores `speed_rad_s`.
- `start_homing()` failures now log the step, the reason and the actuators involved.

## 0.2.0 - 2026-08-07

### Changed

- `HandLifecycle` has five states. `Connecting` and `FaultStopping` were
  removed: `connect()` blocks until the first frame, so `Connecting` was never
  observable, and `FaultStopping` always converged to `Faulted`. **The
  underlying enum values shifted.**
- `set_command()` is rejected outside `Running`. In 0.1.0 it returned success in
  `Connected` and `Stopped`, which have no transmit path, so the hand did not
  move.
- Consumers must request a version: `find_package(aidin_hand2 0.2 REQUIRED)`.
  The compatibility policy is `SameMinorVersion`, so a 0.1 consumer no longer
  configures against 0.2.

### Removed

- `web_bridge` and the GUI moved to the `aidin-hand2-gui` repository. The
  `AIDIN_HAND2_BUILD_WEB_BRIDGE` CMake option is gone.

### Fixed

- Thumb task-IK used a sign opposite to the forward transform, and the thumb q1
  home offset is now 14.0° so joint 0 matches encoder 0.
- `RealtimeBuffer` had a data race: the writer could reuse a slot while the
  reader was still in it.

## 0.1.0 - 2026-08-07

- Initial release.

[Unreleased]: https://github.com/aidinrobotics/aidin-hand2-sdk/compare/v1.0.0...develop
[1.0.0]: https://github.com/aidinrobotics/aidin-hand2-sdk/compare/v0.9.1...v1.0.0
[0.9.1]: https://github.com/aidinrobotics/aidin-hand2-sdk/compare/v0.9.0...v0.9.1
[0.9.0]: https://github.com/aidinrobotics/aidin-hand2-sdk/compare/v0.8.0...v0.9.0
[0.8.0]: https://github.com/aidinrobotics/aidin-hand2-sdk/compare/v0.7.1...v0.8.0
[0.7.1]: https://github.com/aidinrobotics/aidin-hand2-sdk/compare/v0.7.0...v0.7.1
[0.7.0]: https://github.com/aidinrobotics/aidin-hand2-sdk/compare/v0.6.0...v0.7.0
[0.6.0]: https://github.com/aidinrobotics/aidin-hand2-sdk/compare/v0.5.2...v0.6.0
[0.5.2]: https://github.com/aidinrobotics/aidin-hand2-sdk/compare/v0.5.1...v0.5.2
[0.5.1]: https://github.com/aidinrobotics/aidin-hand2-sdk/releases/tag/v0.5.1
