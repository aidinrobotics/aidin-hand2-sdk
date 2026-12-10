[← C++ API Reference](../07_cpp_api_reference.md) | English | [한국어](../../ko/07_cpp_api_reference/logging.md)

# `logging/logging.hpp`

| Symbol | Kind | Description |
|---|---|---|
| [`LogLevel`](#enum-loglevel) | enum | Log level |
| [`LogRecord`](#logrecord) | struct | One log line that the callback receives |
| [`set_log_level()`](#set_log_level) | function | Minimum level of the console sink |
| [`set_log_to_console()`](#set_log_to_console) | function | Console sink on/off |
| [`set_log_to_file()`](#set_log_to_file) | function | File sink on/off |
| [`set_log_directory()`](#set_log_directory) | function | The folder that the log files go to |
| [`flush_log()`](#flush_log) | function | Send out the log that remains |
| [`LogCallback`](#type-aliases) | alias | The callback shape |
| [`set_log_callback()`](#set_log_callback) | function | Relay to an application logger |

---

## enum `LogLevel`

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

The numbers do not change. The lines that the SDK writes at each level are in
[8.1 Sinks](../08_cpp_logging.md#1-sinks).

---

## `LogRecord`

One log line that the callback registered with [`set_log_callback()`](#set_log_callback) receives.

| Field | Type | Description |
|---|---|---|
| `level` | [`LogLevel`](#enum-loglevel) | The level of this line |
| `time` | `std::chrono::system_clock::time_point` | When the event happened |
| `logger` | `std::string` | `aidin_hand2.left` or `aidin_hand2.right`. `aidin_hand2` for a line that does not belong to one robot hand |
| `code` | `std::uint16_t` | The error code from [`error_code`](types_error.md#namespace-error_code). `0` for a line with no code |
| `message` | `std::string` | The body. It does not include the `[left] [E404] ` prefix that the console and the log file add |

---

## `set_log_level()`

```cpp
void set_log_level(LogLevel level);
```

**Parameters**     ｜ `level`: the minimum level of the console sink. The default is `Info`

---

## `set_log_to_console()`

```cpp
void set_log_to_console(bool enabled);
```

**Parameters**     ｜ `enabled`: whether to use the console sink (stderr). The default is `true`

---

## `set_log_to_file()`

```cpp
void set_log_to_file(bool enabled);
```

**Parameters**     ｜ `enabled`: whether to use the file sink. The default is `true`<br>
**Notes**          ｜ If the SDK cannot write in the folder, it writes a warning log and stops
writing to the file. Calling this function or [`set_log_directory()`](#set_log_directory) again makes the SDK try
again. The file names and the folder size limit are in [8.2 File sink](../08_cpp_logging.md#2-file-sink)

---

## `set_log_directory()`

```cpp
void set_log_directory(const std::string& path);
```

**Parameters**     ｜ `path`: the folder that the log files go to. The default is `~/.aidin_hand/log` of the user
who ran the program<br>
**Notes**          ｜ The SDK creates the folder if it does not exist. A change during a run applies from the next
line, in a new file in the new folder

---

## `flush_log()`

```cpp
void flush_log();
```

Sends out the log left in the console sink and the file sink. The call order is in
[8.6 Shutdown](../08_cpp_logging.md#6-shutdown).

---

## Type aliases

```cpp
using LogCallback = std::function<void(const LogRecord&)>;
```

---

## `set_log_callback()`

```cpp
void set_log_callback(LogCallback callback);
```

Passes every line at `Debug` or higher to the callback, regardless of the console sink and file sink settings. Only
one callback is registered at a time, and another call replaces it.

**Parameters**     ｜ `callback`: a function that takes a [`LogRecord`](#logrecord). `nullptr` unregisters it<br>
**Notes**          ｜ The thread that calls the callback and what the callback must respect are in
[8.3 Callback sink](../08_cpp_logging.md#3-callback-sink)
