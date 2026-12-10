[← C++ API Reference](../07_cpp_api_reference.md) | [English](../../en/07_cpp_api_reference/logging.md) | 한국어

# `logging/logging.hpp`

| 심볼 | 종류 | 설명 |
|---|---|---|
| [`LogLevel`](#enum-loglevel) | enum | log level |
| [`LogRecord`](#logrecord) | struct | callback이 받는 log 한 줄 |
| [`set_log_level()`](#set_log_level) | function | console sink의 최소 level |
| [`set_log_to_console()`](#set_log_to_console) | function | console sink on/off |
| [`set_log_to_file()`](#set_log_to_file) | function | file sink on/off |
| [`set_log_directory()`](#set_log_directory) | function | log 파일을 쓰는 폴더 |
| [`flush_log()`](#flush_log) | function | 남은 log 내보내기 |
| [`LogCallback`](#타입-별칭) | alias | callback 형태 |
| [`set_log_callback()`](#set_log_callback) | function | 애플리케이션 logger로 중계 |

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

번호는 바뀌지 않습니다. level마다 SDK가 남기는 줄은 [8.1 Sink](../08_cpp_logging.md#1-sink)에 있습니다.

---

## `LogRecord`

[`set_log_callback()`](#set_log_callback)으로 등록한 callback이 받는 log 한 줄입니다.

| 필드 | 타입 | 설명 |
|---|---|---|
| `level` | [`LogLevel`](#enum-loglevel) | 이 줄의 level |
| `time` | `std::chrono::system_clock::time_point` | 일이 일어난 시각 |
| `logger` | `std::string` | `aidin_hand2.left`나 `aidin_hand2.right`. 한 로봇 핸드에 속하지 않는 줄은 `aidin_hand2` |
| `code` | `std::uint16_t` | [`error_code`](types_error.md#namespace-error_code)의 오류 번호. 번호가 없는 줄은 `0` |
| `message` | `std::string` | 본문. console과 log 파일이 앞에 붙이는 `[left] [E404] `는 들어 있지 않음 |

---

## `set_log_level()`

```cpp
void set_log_level(LogLevel level);
```

**Parameters**     ｜ `level`: console sink의 최소 level. 기본값은 `Info`

---

## `set_log_to_console()`

```cpp
void set_log_to_console(bool enabled);
```

**Parameters**     ｜ `enabled`: console sink(stderr) 사용 여부. 기본값은 `true`

---

## `set_log_to_file()`

```cpp
void set_log_to_file(bool enabled);
```

**Parameters**     ｜ `enabled`: file sink 사용 여부. 기본값은 `true`<br>
**Notes**          ｜ 폴더에 쓸 수 없으면 warning log를 남기고 파일 기록을 멈춥니다. 이 함수나
[`set_log_directory()`](#set_log_directory)를 다시 호출하면 다시 시도합니다. 파일 이름과 폴더 크기 한도는
[8.2 File sink](../08_cpp_logging.md#2-file-sink)에 있습니다

---

## `set_log_directory()`

```cpp
void set_log_directory(const std::string& path);
```

**Parameters**     ｜ `path`: log 파일을 쓰는 폴더. 기본값은 프로그램을 실행한 사용자의 `~/.aidin_hand/log`<br>
**Notes**          ｜ 폴더가 없으면 만듭니다. 실행 중에 바꾸면 다음 줄부터 새 폴더의 새 파일에 씁니다

---

## `flush_log()`

```cpp
void flush_log();
```

console sink와 file sink에 남은 log를 내보냅니다. 호출 순서는 [8.6 종료](../08_cpp_logging.md#6-종료)에 있습니다.

---

## 타입 별칭

```cpp
using LogCallback = std::function<void(const LogRecord&)>;
```

---

## `set_log_callback()`

```cpp
void set_log_callback(LogCallback callback);
```

console sink·file sink 설정과 무관하게 `Debug` 이상의 모든 줄을 callback에 넘깁니다. 등록은 하나뿐이고 다시
호출하면 교체합니다.

**Parameters**     ｜ `callback`: [`LogRecord`](#logrecord)를 받는 함수. `nullptr`이면 해제<br>
**Notes**          ｜ callback을 호출하는 스레드와 callback 안에서 지켜야 할 것은
[8.3 Callback sink](../08_cpp_logging.md#3-callback-sink)에 있습니다
