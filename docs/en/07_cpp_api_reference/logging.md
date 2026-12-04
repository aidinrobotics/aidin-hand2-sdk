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

```cpp
struct LogRecord {
  LogLevel level{LogLevel::Info};
  std::chrono::system_clock::time_point time{};
  std::string logger{};
  std::uint16_t code{0};
  std::string message{};
};
```

One log line that the callback registered with [`set_log_callback()`](#set_log_callback) receives. The console
and the log file show the same fields.

| Field | Type | Description |
|---|---|---|
| `level` | [`LogLevel`](#enum-loglevel) | The level of this line |
| `time` | `std::chrono::system_clock::time_point` | When the event happened. For an event that the control and communication loop reported, the time of the cycle in which it happened |
| `logger` | `std::string` | `aidin_hand2.left` or `aidin_hand2.right`. `aidin_hand2` for a line that does not belong to one robot hand |
| `code` | `std::uint16_t` | The error code from [`error_code`](types_error.md#namespace-error_code). `0` for a line with no code |
| `message` | `std::string` | The body. It does not include the `[left] [E404] ` prefix that the console and the log file add |

---

## `set_log_level()`

```cpp
void set_log_level(LogLevel level);
```

**Parameters**     ｜ `level`: the minimum level of the console sink. The default is `Info`<br>
**Notes**          ｜ Callable at any time, and applies from the next line. The file sink and the callback are
fixed at `Debug`, so this call does not affect them

---

## `set_log_to_console()`

```cpp
void set_log_to_console(bool enabled);
```

**Parameters**     ｜ `enabled`: whether to use the console sink (stderr). The default is `true`<br>
**Notes**          ｜ Callable at any time. A level set with [`set_log_level()`](#set_log_level) while the sink
is off applies when you turn it back on

---

## `set_log_to_file()`

```cpp
void set_log_to_file(bool enabled);
```

- File: one per run, `<program>_<YYYYmmdd-HHMMSS>_<pid>.log`. Past 1 GiB, the next file with `_2`, `_3` appended
- Folder limit: the smaller of 10% of the disk capacity and 4 GiB. Over the limit, the SDK deletes the files of
  finished runs, oldest first, when it opens the first file
- When it cannot write: it leaves one warning log line instead of an exception and stops writing to the file

**Parameters**     ｜ `enabled`: whether to use the file sink. The default is `true`<br>
**Notes**          ｜ After writing stops, calling this function or [`set_log_directory()`](#set_log_directory)
again makes the SDK try again

---

## `set_log_directory()`

```cpp
void set_log_directory(const std::string& path);
```

**Parameters**     ｜ `path`: the folder that the log files go to. The default is `~/.aidin_hand/log` of the user
who ran the program<br>
**Notes**          ｜ The SDK creates the folder if it does not exist. If a file was already being written, the
SDK continues from the next line in a new file in the new folder

---

## `flush_log()`

```cpp
void flush_log();
```

Sends out the log left in the buffers of the console sink and the file sink. The SDK sends out lines at warning
level or higher immediately, so call this function when the `Debug` and `Info` lines must also be written.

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

- Delivery: every line at `Debug` or higher, regardless of the console sink and file sink settings
- Registration: one at a time. Another call replaces it
- Call: in the thread that wrote the log. The SDK discards an exception that the callback throws

**Parameters**     ｜ `callback`: a function that takes a [`LogRecord`](#logrecord). `nullptr` unregisters it<br>
**Notes**          ｜ What the callback must respect is in [C++ logging](../08_cpp_logging.md#3-callback-sink)
