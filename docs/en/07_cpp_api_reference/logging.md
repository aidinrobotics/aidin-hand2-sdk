[← C++ API Reference](../07_cpp_api_reference.md) | English | [한국어](../../ko/07_cpp_api_reference/logging.md)

# `logging/logging.hpp`

| Symbol | Kind | Description |
|---|---|---|
| [`LogLevel`](#loglevel-enum) | enum | The log level |
| [`LogRecord`](#logrecord-struct) | struct | One log line that is passed to the callback |
| [`LogCallback`](#set_log_callback-function) | alias | The type of the callback function |
| [`set_log_level()`](#set_log_level-function) | function | The minimum level of the console sink |
| [`set_log_to_console()`](#set_log_to_console-function) | function | Whether to use the console sink |
| [`set_log_to_file()`](#set_log_to_file-function) | function | Whether to use the file sink |
| [`set_log_directory()`](#set_log_directory-function) | function | The folder to write the log files in |
| [`flush_log()`](#flush_log-function) | function | Writes the remaining log |
| [`set_log_callback()`](#set_log_callback-function) | function | The callback of the application that receives the log |

The enum values in this document do not change, and a new value uses the next number.

---

## `LogLevel` enum

```cpp
enum class LogLevel {
  Trace    = 0,
  Debug    = 1,
  Info     = 2,
  Warn     = 3,
  Error    = 4,
  Critical = 5,
  Off      = 6,
};
```

The lines that the SDK writes at each level are in [8.1 Sinks](../08_cpp_logging.md#1-sinks).

---

## `LogRecord` struct

One log line that is passed to the callback set with the [`set_log_callback()`](#set_log_callback-function) function.

| Field | Type | Description |
|---|---|---|
| `level` | [`LogLevel`](#loglevel-enum) | The level of the log line |
| `time` | `std::chrono::system_clock::time_point` | The time the event happened |
| `logger` | `std::string` | Left hand: `aidin_hand2.left`<br>Right hand: `aidin_hand2.right`<br>A line that does not belong to a specific robot hand: `aidin_hand2` |
| `code` | `std::uint16_t` | The error code in the [`error_code`](types_error.md#error_code-namespace) namespace<br>A line without an error code: `0` |
| `message` | `std::string` | The body of the log line<br>Excludes the `[left] [E404] ` that the console and the log file put in front |

---

## `set_log_level()` function

```cpp
void set_log_level(LogLevel level);
```

**Parameters**     ｜ `level`: the minimum level of the console sink. The default is `Info`

---

## `set_log_to_console()` function

```cpp
void set_log_to_console(bool enabled);
```

**Parameters**     ｜ `enabled`: whether to use the console sink (`stderr`). The default is `true`

---

## `set_log_to_file()` function

```cpp
void set_log_to_file(bool enabled);
```

**Parameters**     ｜ `enabled`: whether to use the file sink. The default is `true`<br>
**Notes**          ｜ If the SDK cannot write in the folder, it writes a warning log and stops writing the file. Calling the
`set_log_to_file()` function or the [`set_log_directory()`](#set_log_directory-function) function again starts the file writing again. The
file names and the folder size limit are in [8.2 File sink](../08_cpp_logging.md#2-file-sink)

---

## `set_log_directory()` function

```cpp
void set_log_directory(const std::string& path);
```

**Parameters**     ｜ `path`: the folder to write the log files in. The default is `~/.aidin_hand/log` of the user who ran the program<br>
**Notes**          ｜ If the folder does not exist, the SDK creates it. When you change the folder during a run, the SDK writes from the next log
line on to a new file in the new folder

---

## `flush_log()` function

```cpp
void flush_log();
```

Writes the log that remains in the console sink and the file sink. The call order is in
[8.6 Shutdown](../08_cpp_logging.md#6-shutdown).

---

## `set_log_callback()` function

```cpp
using LogCallback = std::function<void(const LogRecord&)>;

void set_log_callback(LogCallback callback);
```

Passes every log line at `Debug` or above to the callback, regardless of the console sink and file sink settings. You can set
only one callback, and calling the `set_log_callback()` function again replaces it with the new callback.

**Parameters**     ｜ `callback`: a function that takes a [`LogRecord`](#logrecord-struct) struct as its argument. `nullptr` clears the callback<br>
**Notes**          ｜ The thread that calls the callback and what the callback must follow are in
[8.3 Callback sink](../08_cpp_logging.md#3-callback-sink)
