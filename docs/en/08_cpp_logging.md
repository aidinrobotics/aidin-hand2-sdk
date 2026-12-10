[← AIDIN Hand Gen2 SDK](../../README.md) | English | [한국어](../ko/08_cpp_logging.md)

# C++ logging

Logging sends the log that the SDK writes to three places: the console, a file, and a callback.
This document explains how you configure the three sinks and how you read one log line. For how
you read the `HandState` and `Diagnostics` structs, see [6.7 HandState](06_cpp_usage_guide.md#7-handstate)
and [6.8 Diagnostics](06_cpp_usage_guide.md#8-diagnostics).

## Contents

&nbsp;&nbsp;[**1. Sinks**](#1-sinks)<br>
&nbsp;&nbsp;[**2. File sink**](#2-file-sink)<br>
&nbsp;&nbsp;[**3. Callback sink**](#3-callback-sink)<br>
&nbsp;&nbsp;[**4. When to configure**](#4-when-to-configure)<br>
&nbsp;&nbsp;[**5. Log record**](#5-log-record)<br>
&nbsp;&nbsp;[**6. Shutdown**](#6-shutdown)<br>
&nbsp;&nbsp;[**7. Full example**](#7-full-example)

## 1. Sinks

Each log line that the SDK writes goes to three sinks at the same time: the console, a file, and a
callback. Every line has a severity (level), and each sink writes only the lines at or above the
level set for that sink.

| Sink | Destination | When to use | Default | Level |
|---|---|---|---|---|
| Console | The terminal (`stderr`) | To check the log during the run | On | `Info`<br>Changeable |
| File | A log file | To find a cause after the run ends | On | `Debug`, fixed |
| Callback | A callback of the application | To pass the log to an application logger or to ROS 2 logging | Not set | `Debug`, fixed |

The SDK writes the following log at each level. A lower row has a higher level.

| Level | Log the SDK writes |
|---|---|
| `Debug` | A call failure whose cause is outside the application code, with the Diagnostics table at the moment of the failure<br>The record of opening and closing the CAN socket |
| `Info` | Call results and Connection Info<br>Waiting for the connection<br>Homing steps<br>Actuator error clears<br>Tactile bias application<br>`set_*()` calls rejected because of the lifecycle or the homing state |
| `Warn` | Actuator errors in the `Running` state and their count<br>Data whose receive status is `Inactive` or `Lost`<br>A control and communication loop whose `period_ms` field is 3 ms or more<br>Homing failures<br>`set_*()` calls rejected because of an argument value or a destroyed `HandCore` object |
| `Critical` | The event that changed the lifecycle to `Faulted`, with the Diagnostics table<br>A `clear_fault()` function failure<br>The stop sent when the program ends |

The SDK writes no log at the `Trace` or `Error` level.

The following example lowers the level of the console sink and then turns the output off.

```cpp
namespace ah2 = aidin_hand2;

ah2::set_log_level(ah2::LogLevel::Debug);   // applies to the console sink only
ah2::set_log_to_console(false);             // turns the console output off
```

Passing the `Off` value of the [`LogLevel`](07_cpp_api_reference/logging.md#loglevel-enum) enum to the
[`set_log_level()`](07_cpp_api_reference/logging.md#set_log_level-function) function also stops the console
output, but passing another level to the `set_log_level()` function starts the console output again. To keep
the console output off, pass `false` to the
[`set_log_to_console()`](07_cpp_api_reference/logging.md#set_log_to_console-function) function.

## 2. File sink

The file sink writes every line from `Debug` up to the log file.

| Item | Value |
|---|---|
| Folder | `~/.aidin_hand/log` of the user who runs the program<br>Change it with the [`set_log_directory()`](07_cpp_api_reference/logging.md#set_log_directory-function) function |
| File | One per run<br>Created when the first line is written |
| File name | `<program>_<YYYYmmdd-HHMMSS>_<pid>.log`<br>Past 1 GiB: the next file with `_2`, `_3` appended |
| Folder size | The smaller of 10% of the disk capacity and 4 GiB<br>Past that: the SDK deletes the files of finished runs, oldest first, when it creates the first file of a run |
| Flush | `Warn` and above: immediately<br>`Info` and below: about every 1 s |

The following example changes the log folder and then turns the log file output off.

```cpp
ah2::set_log_directory("/var/log/my_robot");   // creates one file per run in this folder
ah2::set_log_to_file(false);                   // stops writing the log file
```

To use a folder other than the default, create the folder during deployment and grant write
permission to the user who runs the program. If the specified folder does not exist, the SDK creates it,
and creating it needs write permission on the parent folder. The following example creates the
`/var/log/my_robot` folder, which the `robot` user can write.

```bash
sudo install -d -o robot -g robot -m 0750 /var/log/my_robot
```

Move a log file that you must keep for a long time to another folder before the folder size exceeds
the limit.

> [!WARNING]
> If the SDK cannot write in the log folder, it writes a warning log,
> `log file off, cannot write in <folder> (<reason>)`, and stops writing the file. If you turned the
> console output off and set no callback, the `log file off` warning log is not output either. After you
> start the program, check that the log file is created and that its size grows.

## 3. Callback sink

The SDK calls the callback once per log line with a [`LogRecord`](07_cpp_api_reference/logging.md#logrecord-struct)
struct as the argument. The following example writes the fields of the `LogRecord` struct to an
application logger in the callback.

```cpp
ah2::set_log_callback([](const ah2::LogRecord& record) {
  app_logger.write(map_level(record.level), record.logger, record.code, record.message);
});
```

| Field | Type | Description |
|---|---|---|
| `level` | [`LogLevel`](07_cpp_api_reference/logging.md#loglevel-enum) | The level of the log line |
| `time` | `std::chrono::system_clock::time_point` | The time the event happened |
| `logger` | `std::string` | Left hand: `aidin_hand2.left`<br>Right hand: `aidin_hand2.right`<br>A line that does not belong to one robot hand: `aidin_hand2` |
| `code` | `std::uint16_t` | The error code<br>A line without an error code: `0` |
| `message` | `std::string` | The body of the log line<br>Excludes the `[left] [E404] ` that the console and the log file put in front |

Only one callback is set. Calling the
[`set_log_callback()`](07_cpp_api_reference/logging.md#set_log_callback-function) function again replaces
the callback, and passing `nullptr` clears it.

The SDK calls the callback synchronously on the thread that wrote the log. Inside the callback,
follow these rules.

- Do not do blocking I/O or wait on a lock. Add the `LogRecord` struct to a queue and return right away.
- Do not call an SDK function.
- Do not throw an exception out of the callback.

The following example turns the console output off, adds the `LogRecord` struct to a queue in the callback, and
returns right away.

```cpp
ah2::set_log_to_console(false);
ah2::set_log_callback([&queue](const ah2::LogRecord& record) noexcept {
  queue.try_push(record);
});
```

If the callback returns late, the SDK cannot write some events that the control and communication loop
detected to the log, and it writes the warning log `<count> realtime events dropped (event ring full)`.

## 4. When to configure

The [`create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate) function writes a warning log when
the `disabled_actuators` field has an index outside the range, so configure the sinks before you call the
`create()` function.

The following example configures the three sinks, then creates a `Hand` object and connects it.

```cpp
ah2::set_log_level(ah2::LogLevel::Info);
ah2::set_log_directory("/var/log/my_robot");
ah2::set_log_callback(callback);

ah2::Hand hand = manager.create(config);
hand.connect();
```

You can call the logging setting functions during the run as well, and a changed setting applies
from the next log line.

## 5. Log record

The following example shows two log lines that the SDK wrote.

```text
[1764748800.123456789] [aidin_hand2] [info]     [left] homing complete, home position established
[1764748800.223456789] [aidin_hand2] [critical] [left] [E403] communication lost (no position (0x221), velocity (0x222), current (0x223), status (0x224))
```

One log line consists of the following parts.

| Part | Description |
|---|---|
| `[epoch.nanosecond]` | The time the event happened (wall clock) |
| `[aidin_hand2]` | The logger name |
| `[info]` | The level<br>Console: padded to 10 columns, colored by level |
| `[left]` | Which side the robot hand is<br>Shown only on lines that belong to one robot hand |
| `[E404]` | The error code<br>Shown only on lines that have an error code<br>Cause and fix: [13. Error messages and fixes](13_error_messages.md) |
| message | The body |

A line for an event that the control and communication loop detected can come after a line with a
later time. Use the `[epoch.nanosecond]` time to judge the order of the events.

When the [`connect()`](07_cpp_api_reference/hand.md#handconnect) function succeeds, the SDK writes a
multi-line Connection Info record as an info log. Connection Info contains the settings of the
[`HandConfig`](07_cpp_api_reference/types_config.md#handconfig-struct) struct and the run environment
applied to the control and communication loop. The following example shows the message part of Connection Info.

```text
[left] connected
-------------------------- Connection Info -------------------------
side        left
model       gen2
interface   can0
rate        500 Hz
mode        tactile_included
safety      actuator safe, tactile safe
auto_home   on
scheduler   SCHED_FIFO 90
cpu         3
affinity    0-7
memory      locked
actuators   16
disabled    0
errors      0
sdk         1.0.0
--------------------------------------------------------------------
```

| Row | Description |
|---|---|
| `side`, `model`, `interface` | The `hand_side`, `hand_model` and `interface_name` fields of the `HandConfig` struct |
| `rate` | The period of the control and communication loop<br>Fixed at 500 Hz |
| `mode` | The `connection_mode` field |
| `safety` | The `actuator_safety_policy` and `tactile_safety_policy` fields |
| `auto_home` | The `auto_home` field |
| `scheduler` | The `SCHED_FIFO` priority of the control and communication loop<br>Without the privilege: `SCHED_OTHER` |
| `cpu` | The CPU that the control and communication loop is running on |
| `affinity` | The CPUs that the control and communication loop can run on, written as `0-7` or `2`<br>Pinned with the `rt_cpu_affinity` field: the one pinned CPU |
| `memory` | The memory lock of the control and communication loop<br>Locked: `locked`<br>Not locked: `not locked` |
| `actuators` | The total number of actuators |
| `disabled` | The number of actuators that the `disabled_actuators` field specifies |
| `errors` | The number of actuators that reported an error at connect |
| `sdk` | The SDK version |

When the lifecycle changes to `Faulted`, the SDK writes the cause and the Diagnostics table of that moment as
one critical log line. The following example shows the message part of the log in which the 3rd actuator error
counted in the `Running` state changed the lifecycle to `Faulted`.

```text
[left] [E507] actuator error limit reached (3 of 3), 1 actuator in error:
actuator 9 FollowingError (0x8611)
---------------------------- Diagnostics ---------------------------
alert       Error
lifecycle   Faulted
homing      Succeeded
rejected    0
counted     2 OverCurrentError (0x2310), 7 EnableLost, 9 FollowingError (0x8611)
loop        48211 cycles, 0 deadline misses, period 2.00 ms, compute 0.12 ms

actuator    enabled   issue                   error
0           yes       None                    None
...
9           no        ErrorLimitReached       FollowingError (0x8611)
...

frame       id     status    ms        frame       id     status    ms
position    0x121  Ok        2.0       thumb       0x131  Ok        2.0
...
--------------------------------------------------------------------
```

| Row | Description |
|---|---|
| `alert`, `lifecycle`, `homing`, `rejected` | The `alert`, `lifecycle`, `homing_state` and `rejected_command_count` fields of the `Diagnostics` struct |
| `counted` | The actuator errors counted in the `Running` state (actuator index and error, in counted order)<br>No error counted: the row is omitted |
| `loop` | The `loop_health` field |
| actuator table | The `enabled`, `issue` and `actuator_error_code` fields per actuator<br>An actuator specified in the `disabled_actuators` field: `disabled` |
| frame table | Per data kind, the CAN ID of the robot hand and the status and period (ms) from the `comms_health` field<br>Period value NaN: `-`<br>ID of the transmit data `command`: `-` |

For a call failure whose cause is outside the application code, when the lifecycle did not change to `Faulted`, the SDK
writes the same text as the exception and the Diagnostics table of the moment of the failure as a debug log.

When a `set_*()` function or the `reset_tactile_bias()` function rejects a request, the SDK writes the reason to the log
([6.9.2 Rejections](06_cpp_usage_guide.md#92-rejections)). The following example shows the log that the SDK wrote for
rejected calls.

```text
[left] [E205] cannot set command: not homed
[left] [E204] cannot set command: not running (4999 more since the last line)
```

When the same function is rejected again with the same error code within 10 s, the SDK writes no log and counts the
rejection instead. The first log the SDK writes after 10 s ends with `(<N> more since the last line)`, where `<N>` is
the number of rejections left out. The SDK writes no log for an accepted call.

An exception that an SDK function throws does not show at the default level of the console sink, so write the string that the
`what()` function of the exception returns to the application log once. The string that the
[`Exception::what()`](07_cpp_api_reference/types_error.md#exception-class) function returns carries the error code too,
so you can match it with the SDK log line of the same error code. The following example writes the string that the
`what()` function of an exception returns to the application log.

```cpp
try {
  // an SDK call
} catch (const ah2::Exception& error) {
  app_logger.error("SDK {}", error.what());
}
```

The cause and fix of each error code are in [13. Error messages and fixes](13_error_messages.md).

> [!IMPORTANT]
> Do not rely on the log for a safety decision. Read the `alert` and `lifecycle` fields of the
> [`Diagnostics`](06_cpp_usage_guide.md#8-diagnostics) struct and the
> [actuator state](06_cpp_usage_guide.md#85-actuator-state) directly. Build a safety circuit that you placed
> outside the SDK so that it does not rely on the log either.

## 6. Shutdown

When the program ends, call the [`destroy_all()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy_all)
function to confirm the stop and close the connection, and then flush the log. The call is the following 2 lines.

```cpp
manager.destroy_all();   // for a robot hand in the Running state, confirms the stop and then closes the connection
ah2::flush_log();
```

The [`flush_log()`](07_cpp_api_reference/logging.md#flush_log-function) function writes the remaining log and
does not send a stop to the robot hand. Call the `flush_log()` function after the `destroy_all()` function. For what
happens when the program ends without destroying the objects, see
[6.10 Program exit](06_cpp_usage_guide.md#10-program-exit).

## 7. Full example

The following example configures the three sinks, writes the string that the `what()` function of an exception returns to the
application log, and then shuts down in the order
[`destroy_all()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy_all) →
[`flush_log()`](07_cpp_api_reference/logging.md#flush_log-function).

```cpp
#include <iostream>
#include <string>
#include <aidin_hand2/aidin_hand2.hpp>

namespace ah2 = aidin_hand2;

// ------------------------------ Application ---------------------------------
// This example prints the log to standard output. To write it to an application logger,
// convert the level to the level of that logger

void app_log(ah2::LogLevel level, const std::string& logger, const std::string& message)
{
  std::cout << "[app] [" << static_cast<int>(level) << "] [" << logger << "] " << message << '\n';
}

// -------------------------------- Logging -----------------------------------

int main()
{
  // Decide the sinks before create()
  ah2::set_log_level(ah2::LogLevel::Info);                   // applies to the console sink only
  ah2::set_log_directory("/var/log/my_robot");               // everything from Debug up, one file per run
  ah2::set_log_callback([](const ah2::LogRecord& record) noexcept {
    app_log(record.level, record.logger, record.message);    // returns right away
  });

  ah2::HandManager manager;
  int exit_code = 0;

  try {
    ah2::HandConfig config{"can0", ah2::HandSide::Left, ah2::HandModel::Gen2};
    ah2::Hand hand = manager.create(config);
    hand.connect();
    hand.run();

    // The control code

  } catch (const ah2::Exception& error) {
    // Write what(), which carries the error code, to the application log
    app_log(ah2::LogLevel::Error, "app", error.what());
    exit_code = 1;
  }

  manager.destroy_all();   // confirms the stop and then closes the connection
  ah2::flush_log();        // writes the remaining log
  return exit_code;
}
```

The example declares the `HandManager` object (`manager`) outside the `try`, so the shutdown runs in the order
`destroy_all()` → `flush_log()` even when an exception leaves the `try`. If you leave the work to the destruction of the
`HandManager` object instead of the `destroy_all()` function, the `flush_log()` function runs before the destruction of
the `HandManager` object.
