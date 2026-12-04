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
| `Trace` | Nothing |
| `Debug` | A failure whose cause lies outside the application code (E3xx or above) with the Diagnostics table at that moment, and the record of opening and closing the CAN socket |
| `Info` | Call results (such as `connect() succeeded`), Connection Info, waiting for the connection, homing steps, actuator error clears, and tactile bias application |
| `Warn` | Actuator errors during a run and their count, missing or lost frames, a slow control and communication loop, homing failures, and commands rejected for invalid values |
| `Error` | Nothing |
| `Critical` | The event that made the hand `Faulted` with the Diagnostics table, a `clear_fault()` failure, and the quick stop sent when the program ends |
| `Off` | Nothing. The value that turns the console output off |

The console sink defaults to `Info`, so it does not show `Debug` lines, while the file sink and the
callback sink receive everything from `Debug` up.

The following example lowers the level of the console sink and then turns the output off.

```cpp
namespace ah2 = aidin_hand2;

ah2::set_log_level(ah2::LogLevel::Debug);   // applies to the console sink only
ah2::set_log_to_console(false);             // turns the console output off
```

- [`set_log_level()`](07_cpp_api_reference/logging.md#set_log_level) applies to the console sink only.
- The `Off` value of [`LogLevel`](07_cpp_api_reference/logging.md#enum-loglevel) also stops the
  console output, but another `set_log_level()` call brings the output back. To keep it off, pass
  `false` to [`set_log_to_console()`](07_cpp_api_reference/logging.md#set_log_to_console).
- `Trace` matches `Debug`, because the SDK writes no line at the `Trace` level.

## 2. File sink

The file sink writes the log to a file. Look at this file to find the cause of a problem after the
run ends. The file also holds every debug line that the default console level hides, such as the
Diagnostics table of a failed call.

| Item | Value |
|---|---|
| Folder | `~/.aidin_hand/log` of the user who runs the program. Change it with [`set_log_directory()`](07_cpp_api_reference/logging.md#set_log_directory) |
| File | One per run. Created when the first line is written |
| File name | `<program>_<YYYYmmdd-HHMMSS>_<pid>.log`. Past 1 GiB, the next file gets `_2`, `_3` appended |
| Folder size | The smaller of 10% of the disk capacity and 4 GiB. Past that, the SDK deletes the files of finished runs, oldest first |
| Flush | Immediately at `Warn` and above. Otherwise about every second |

- The SDK deletes old files when a run creates its first file. It does not delete the files of
  another program that is running.
- When several programs share one folder, each run still gets its own file.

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

The SDK does not write every cycle. It writes only on a state transition or an event, so the event
rate rather than the run time decides how fast the files grow. Move a file that you must keep for a
long time out of the folder before the folder reaches its size limit.

> [!WARNING]
> If the SDK cannot write in the folder, it writes one warning line,
> `log file off, cannot write in <folder> (<reason>)`, instead of throwing an exception, and stops
> writing the file. If you also turned the console off and registered no callback, no signal remains
> at all. After you start the program, check that the file appeared and that it is growing.

## 3. Callback sink

The callback sink passes the log to a function (callback) that the application registers. Use it to
write the SDK log to an application logger or to ROS 2 logging as well. The callback receives one
log line as a [`LogRecord`](07_cpp_api_reference/logging.md#logrecord).

```cpp
ah2::set_log_callback([](const ah2::LogRecord& record) {
  app_logger.write(map_level(record.level), record.logger, record.code, record.message);
});
```

| `LogRecord` field | Content |
|---|---|
| `level` | The level of this line |
| `time` | The time the event happened. For an event that the control and communication loop reported, the time of the cycle in which it happened |
| `logger` | `aidin_hand2.left` or `aidin_hand2.right`. `aidin_hand2` for a line that does not belong to one robot hand |
| `code` | The error code. `0` for a line without a code |
| `message` | The body. It does not hold the `[left] [E404] ` that the console and the log file put in front |

| Item | Value |
|---|---|
| Level | Everything from `Debug` up |
| Count | One. Another call replaces it, `nullptr` clears it |
| Other sinks | Independent of the console and file sinks |

The SDK calls the callback synchronously on the thread that wrote the log: the application thread
that called an SDK function, or the log thread of the SDK. The control loop thread calls it only once,
when the loop ends on an internal error (E602). Follow these rules.

- Do not do slow work (blocking I/O, waiting on a lock). Push to a queue and return right away, as
  below.
- Do not call an SDK function inside the callback. The log that the function writes calls the same
  callback again.
- The SDK discards an exception that the callback throws, so that log line is lost. Do not let an
  exception escape.

```cpp
ah2::set_log_to_console(false);
ah2::set_log_callback([&queue](const ah2::LogRecord& record) noexcept {
  queue.try_push(record);
});
```

A callback that returns late lets events of the control loop pile up before they reach the log.
Past a limit, the SDK cannot write some events to the log and writes the warning
`<count> realtime events dropped (event ring full)`. The control loop itself does not slow down.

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

You can call the setting functions at any time, and each applies from the next line. If you call
`set_log_directory()` during the run, the SDK creates a new file in that folder and continues
writing there.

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

For an event that the control and communication loop reported, the time is that of the cycle in
which the event happened. The log thread of the SDK collects and writes the events every 2 ms, so
the order of the lines in the file can differ slightly from the order of their times.

When [`connect()`](07_cpp_api_reference/hand.md#handconnect) succeeds, the SDK writes a multi-line
Connection Info record at the info level. It shows in one place the settings of this run and the
run environment that the control loop got. The example below shows the message part only.

```text
[left] connect() succeeded
-------------------------- Connection Info -------------------------
side        left
model       gen2
interface   can0
rate        500 Hz
mode        hand_and_tactile
safety      hand safe, tactile safe
auto_home   on
scheduler   SCHED_FIFO 90
cpu         3
affinity    none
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
| `safety` | The `hand_safety_policy` and `tactile_safety_policy` fields |
| `auto_home` | The `auto_home` field |
| `scheduler` | The `SCHED_FIFO` priority of the control loop, or `SCHED_OTHER` without the privilege |
| `cpu` | The CPU the control loop runs on |
| `affinity` | The `rt_cpu_affinity` field, `none` for `-1` |
| `memory` | `locked` if the memory of the control loop is locked, `not locked` otherwise |
| `actuators` | The total number of actuators |
| `disabled` | How many actuators the `disabled_actuators` field turns off |
| `errors` | How many actuators reported an error at connect |
| `sdk` | The SDK version |

The SDK log also holds events that happen apart from any call. Actuator errors, missing frames and a
slow control loop go to the warning level, and an event that has an error code carries that code.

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
1           yes       None                    None
...
9           no        ErrorLimitReached       FollowingError (0x8611)
...
15          yes       None                    None

frame       ms        frame       ms
position    2.0       thumb       2.0
velocity    2.0       index       2.0
current     2.0       middle      2.0
status_word 2.0       ring        2.0
                      baby        2.0
                      palm1_upper 2.0
                      palm1_lower 2.0
                      palm2       2.0
--------------------------------------------------------------------
```

| Row | Description |
|---|---|
| `alert`, `lifecycle`, `homing`, `rejected` | The `alert`, `lifecycle`, `homing_state` and `rejected_command_count` fields of `Diagnostics` |
| `counted` | The actuator errors counted in the current run, as actuator index and error, in order. The row is absent when no error was counted |
| `loop` | The `loop_health` field |
| actuator table | `enabled`, `issue` and the error code per actuator. An actuator in the `disabled_actuators` field shows `disabled` |
| frame table | The `link_health` value (ms) per frame. `0` means never arrived, `-1` means lost |

For a failure whose cause lies outside the application code, such as CAN setup, communication or an
actuator (E3xx or above), the Diagnostics table at the moment of the failure goes to the debug level under
the same text as the exception, unless the hand became `Faulted`. A failure from a wrong argument or call
order (E1xx, E2xx) is not written.

- A failure that received no frame from the robot hand writes the text only.
- The default console level (`Info`) does not show this record, and only the log file and the callback
  receive it.

An exception that a function throws does not show at the default console level, so write `what()`
to the application log one time.
[`Exception::what()`](07_cpp_api_reference/types_error.md#exception--stdruntime_error) carries an
error code such as `[E403]` too, which lines it up with the SDK log by the same code.

```cpp
try {
  // an SDK call
} catch (const ah2::Exception& error) {
  app_logger.error("SDK {}", error.what());
}
```

The cause and fix of each code are in [Error messages](13_error_messages.md). For what you must
record alongside to trace the cause of an incident, see the
[C++ usage guide](06_cpp_usage_guide.md#83-diagnostic-record).

> [!IMPORTANT]
> Do not rely on the log for a safety decision. Read the `alert` and `lifecycle` fields of
> [`Diagnostics`](06_cpp_usage_guide.md#8-diagnostics) and the
> [actuator errors](06_cpp_usage_guide.md#81-actuator-errors) directly. The same holds for a safety
> circuit that you placed outside the SDK.

## 6. Shutdown

The shutdown order stops the robot hand first and then flushes the log.

```cpp
manager.destroy_all();   // confirms the quick stop of a hand in Running and closes the connection
ah2::flush_log();
```

[`flush_log()`](07_cpp_api_reference/logging.md#flush_log) is not a function that stops the robot
hand. Do not swap the order. For what happens when the program ends without destroying the hand, see
[6.9.5 When the program ends](06_cpp_usage_guide.md#95-when-the-program-ends).

## 7. Full example

The following example sets all three sinks, writes an exception as well, and then shuts down in
order. It keeps the logging setup ahead of
[`create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate) and places
[`flush_log()`](07_cpp_api_reference/logging.md#flush_log) after the robot hand shuts down.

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
that an exception took. If you leave the work to the destructor of `manager`, `flush_log()` runs
before the robot hand shuts down.
