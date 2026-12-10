[← AIDIN Hand Gen2 SDK](../../README.md) | English | [한국어](../ko/08_cpp_logging.md)

# C++ logging

Logging sends the log that the SDK writes to three places: the console, a file, and a callback.
This document explains how you configure the three sinks and how you read one log line. For how
you read state and diagnostics, see the [C++ usage guide](06_cpp_usage_guide.md#7-handstate).

## Contents

&nbsp;&nbsp;[**1. Sinks**](#1-sinks)<br>
&nbsp;&nbsp;[**2. File sink**](#2-file-sink)<br>
&nbsp;&nbsp;[**3. Callback sink**](#3-callback-sink)<br>
&nbsp;&nbsp;[**4. When to configure**](#4-when-to-configure)<br>
&nbsp;&nbsp;[**5. Log record**](#5-log-record)<br>
&nbsp;&nbsp;[**6. Shutdown**](#6-shutdown)<br>
&nbsp;&nbsp;[**7. Full example**](#7-full-example)

## 1. Sinks

Each log line that the SDK writes goes to three destinations at the same time, and each destination
is called a sink. Every line has a severity (level), and a sink receives only the lines at or above
its own level.

| Sink | Destination | When to use | Default | Level |
|---|---|---|---|---|
| console | The terminal (`stderr`) | To watch the log during the run | On | `Info`. You can change it |
| file | A log file | To find a cause after the run ends | On | `Debug`, fixed |
| callback | A function that the application registers | To pass the log to an application logger or to ROS 2 logging | none | `Debug`, fixed |

The levels and the lines that the SDK writes at each level are as follows. Severity increases from
top to bottom.

| Level | What the SDK writes at this level |
|---|---|
| `Debug` | A call that failed for a cause outside the application code, with the Diagnostics table at that moment, and the record of opening and closing the CAN socket |
| `Info` | Call results, Connection Info, waiting for the connection, homing steps, actuator error clears, tactile bias application, and `set_*()` calls rejected because the robot hand was not ready |
| `Warn` | Actuator errors during a run and their count, missing or lost frames, a slow control and communication loop, homing failures, and `set_*()` calls rejected for a wrong argument or a destroyed hand |
| `Critical` | The event that made the hand `Faulted` with the Diagnostics table, a `clear_fault()` failure, and the stop sent when the program ends |

The SDK writes no line at the `Trace` or `Error` level.

The following example lowers the level of the console sink and then turns the output off.

```cpp
namespace ah2 = aidin_hand2;

ah2::set_log_level(ah2::LogLevel::Debug);   // applies to the console sink only
ah2::set_log_to_console(false);             // turns the console output off
```

Passing the `Off` value of [`LogLevel`](07_cpp_api_reference/logging.md#enum-loglevel) to
[`set_log_level()`](07_cpp_api_reference/logging.md#set_log_level) also stops the console output, but
another `set_log_level()` call brings the output back. To keep it off, pass `false` to
[`set_log_to_console()`](07_cpp_api_reference/logging.md#set_log_to_console).

## 2. File sink

The file sink writes every line from `Debug` up to the log file.

| Item | Value |
|---|---|
| Folder | `~/.aidin_hand/log` of the user who runs the program. Change it with [`set_log_directory()`](07_cpp_api_reference/logging.md#set_log_directory) |
| File | One per run. Created when the first line is written |
| File name | `<program>_<YYYYmmdd-HHMMSS>_<pid>.log`. Past 1 GiB, the next file gets `_2`, `_3` appended |
| Folder size | The smaller of 10% of the disk capacity and 4 GiB. Past that, the SDK deletes the files of finished runs, oldest first, when it creates the first file |
| Flush | Immediately at `Warn` and above. About every second at `Info` and below |

The following example changes the folder and then turns the log file off.

```cpp
ah2::set_log_directory("/var/log/my_robot");   // creates one file per run in this folder
ah2::set_log_to_file(false);                   // stops writing the log file
```

To use a folder other than the default, create the folder during deployment and grant write
permission. If the folder does not exist, the SDK creates it, but that needs write permission on the
parent folder.

```bash
sudo install -d -o robot -g robot -m 0750 /var/log/my_robot
```

Move a file that you must keep for a long time out of the folder before the folder reaches its size
limit.

> [!WARNING]
> If the SDK cannot write in the folder, it writes one warning line,
> `log file off, cannot write in <folder> (<reason>)`, and stops
> writing the file. If you also turned the console off and registered no callback, no signal remains
> at all. After you start the program, check that the file appeared and that it is growing.

## 3. Callback sink

The callback receives one log line as a [`LogRecord`](07_cpp_api_reference/logging.md#logrecord).

```cpp
ah2::set_log_callback([](const ah2::LogRecord& record) {
  app_logger.write(map_level(record.level), record.logger, record.code, record.message);
});
```

| `LogRecord` field | Content |
|---|---|
| `level` | The level of this line |
| `time` | The time the event happened |
| `logger` | `aidin_hand2.left` or `aidin_hand2.right`. `aidin_hand2` for a line that does not belong to one robot hand |
| `code` | The error code. `0` for a line without a code |
| `message` | The body. It does not hold the `[left] [E404] ` that the console and the log file put in front |

Only one callback is registered. Another call replaces it, and passing `nullptr` clears it.

The SDK calls the callback synchronously on the thread that wrote the log. Inside the callback,
follow these rules.

- Do not do slow work (blocking I/O, waiting on a lock). Push to a queue and return right away, as
  below.
- Do not call an SDK function.
- Do not let an exception escape.

```cpp
ah2::set_log_to_console(false);
ah2::set_log_callback([&queue](const ah2::LogRecord& record) noexcept {
  queue.try_push(record);
});
```

If the callback returns late, the SDK cannot write some events of the control and communication
loop to the log and writes the warning `<count> realtime events dropped (event ring full)`.

## 4. When to configure

Decide the sinks before [`create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate).
Otherwise the warning that `create()` writes (an index outside the range in the `disabled_actuators`
field) does not reach the place that you want.

The following order sets all three sinks and then creates the hand.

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

One log line consists of the following pieces.

```text
[1764748800.123456789] [aidin_hand2] [info]     [left] homing complete, home position established
[1764748800.223456789] [aidin_hand2] [critical] [left] [E403] communication lost (no position, velocity, current, status_word)
```

| Piece | Description |
|---|---|
| `[epoch.nanosecond]` | The time the event happened (wall clock) |
| `[aidin_hand2]` | The logger name |
| `[info]` | The level. The console sink pads it to 10 columns and colors it |
| `[left]` | Which side the robot hand is. Only on lines that belong to one robot hand |
| `[E404]` | The error code. Only on lines whose cause and fix are in [Error messages](13_error_messages.md) |
| message | The body |

A line for an event that the control and communication loop reported can come after a line with a
later time. Use the `[epoch.nanosecond]` time to judge the order.

When [`connect()`](07_cpp_api_reference/hand.md#handconnect) succeeds, the SDK writes a multi-line
Connection Info record at the info level. It shows in one place the settings of this run and the
run environment actually applied to the control loop. The example below shows the message part only.

```text
[left] connect() succeeded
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
| `side`, `model`, `interface` | The `hand_side`, `hand_model` and `interface_name` fields of `HandConfig` |
| `rate` | The rate of the control loop, fixed at 500 Hz |
| `mode` | The `connection_mode` field |
| `safety` | The `actuator_safety_policy` and `tactile_safety_policy` fields |
| `auto_home` | The `auto_home` field |
| `scheduler` | The `SCHED_FIFO` priority of the control loop, or `SCHED_OTHER` without the privilege |
| `cpu` | The CPU the control loop runs on |
| `affinity` | The CPUs the control loop can run on, written as `0-7` or `2`. One CPU when the `rt_cpu_affinity` field pinned it |
| `memory` | `locked` if the memory of the control loop is locked, `not locked` otherwise |
| `actuators` | The total number of actuators |
| `disabled` | How many actuators the `disabled_actuators` field turns off |
| `errors` | How many actuators reported an error at connect |
| `sdk` | The SDK version |

When the hand becomes `Faulted`, one critical line carries the cause together with the Diagnostics
table of that moment. The following is the message part of a record in which the 3rd actuator error
of the current run made the hand `Faulted`.

```text
[right] [E507] actuator error limit reached (3 of 3), 1 actuator in error:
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

frame       id     ms        frame       id     ms
position    0x121  2.0       thumb       0x131  2.0
...
--------------------------------------------------------------------
```

| Row | Description |
|---|---|
| `alert`, `lifecycle`, `homing`, `rejected` | The `alert`, `lifecycle`, `homing_state` and `rejected_command_count` fields of `Diagnostics` |
| `counted` | The actuator errors counted in the current run (actuator index and error, in counted order). The row is absent when there are none |
| `loop` | The `loop_health` field |
| actuator table | `enabled`, `issue` and the error code per actuator. An actuator in the `disabled_actuators` field shows `disabled` |
| frame table | The robot hand's CAN ID and the `link_health` value (ms) per frame. `0` means never arrived, `-1` means lost |

For a call that failed for a cause outside the application code, the SDK writes the Diagnostics table
at the moment of the failure at the debug level under the same text as the exception, unless the hand
became `Faulted`.

When the SDK rejects a call to a `set_*()` function or `reset_tactile_bias()`, it writes the reason to the
log ([6.9.1 Exceptions and rejections](06_cpp_usage_guide.md#91-exceptions-and-rejections)).

```text
[left] [E205] cannot set command: not homed
[left] [E204] cannot set command: not running (4999 more since the last line)
```

When the SDK rejects the same function with the same error code again within 10 s, it does not write
a line and counts the rejection instead. The first line it writes after 10 s ends with
`(<N> more since the last line)`, where `<N>` is the number of rejections left out. The SDK writes
nothing when it accepts a call again.

An exception that a function throws does not show at the default console level, so write `what()`
to the application log one time.
[`Exception::what()`](07_cpp_api_reference/types_error.md#exception--stdruntime_error) carries the
error code too, so you can match it with the SDK log line of the same code.

```cpp
try {
  // an SDK call
} catch (const ah2::Exception& error) {
  app_logger.error("SDK {}", error.what());
}
```

The cause and fix of each code are in [Error messages](13_error_messages.md).

> [!IMPORTANT]
> Do not rely on the log for a safety decision. Read the `alert` and `lifecycle` fields of
> [`Diagnostics`](06_cpp_usage_guide.md#8-diagnostics) and the
> [actuator errors](06_cpp_usage_guide.md#81-actuator-errors) directly. The same holds for a safety
> circuit that you placed outside the SDK.

## 6. Shutdown

The shutdown order stops the robot hand first and then flushes the log.

```cpp
manager.destroy_all();   // confirms the stop of a hand in Running and closes the connection
ah2::flush_log();
```

[`flush_log()`](07_cpp_api_reference/logging.md#flush_log) is not a function that stops the robot
hand. Do not swap the order. For what happens when the program ends without destroying the hand, see
[6.9.5 When the program ends](06_cpp_usage_guide.md#95-when-the-program-ends).

## 7. Full example

The following example sets all three sinks, writes an exception as well, and then shuts down in
order.

```cpp
#include <iostream>
#include <string>
#include <aidin_hand2/aidin_hand2.hpp>

namespace ah2 = aidin_hand2;

// ------------------------------ Application ---------------------------------
// this example prints straight to standard output. to pass the log to an application
// logger, convert the level to that logger's level and hand it over

void app_log(ah2::LogLevel level, const std::string& logger, const std::string& message)
{
  std::cout << "[app] [" << static_cast<int>(level) << "] [" << logger << "] " << message << '\n';
}

// -------------------------------- Logging -----------------------------------

int main()
{
  // decide the sinks before create()
  ah2::set_log_level(ah2::LogLevel::Info);                   // applies to the console sink only
  ah2::set_log_directory("/var/log/my_robot");               // everything from Debug up, one file per run
  ah2::set_log_callback([](const ah2::LogRecord& record) noexcept {
    app_log(record.level, record.logger, record.message);    // returns right away
  });

  ah2::HandManager manager;
  int exit_code = 0;

  try {
    ah2::HandConfig config{"can0", ah2::HandSide::Right, ah2::HandModel::Gen2};
    ah2::Hand hand = manager.create(config);
    hand.connect();
    hand.run();

    // the control code

  } catch (const ah2::Exception& error) {
    // write what(), which carries the error code, to the application log
    app_log(ah2::LogLevel::Error, "app", error.what());
    exit_code = 1;
  }

  manager.destroy_all();   // stops the robot hand and closes the connection
  ah2::flush_log();        // sends out the log that remains
  return exit_code;
}
```

The example declares `manager` outside the `try` so that the shutdown order holds even on a path
that an exception took. If you leave the work to the destructor of `manager`, [`flush_log()`](07_cpp_api_reference/logging.md#flush_log) runs
before the robot hand shuts down.
