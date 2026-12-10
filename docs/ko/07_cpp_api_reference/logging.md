[← C++ API Reference](../07_cpp_api_reference.md) | [English](../../en/07_cpp_api_reference/logging.md) | 한국어

# `logging/logging.hpp`

| 심볼 | 종류 | 설명 |
|---|---|---|
| [`LogLevel`](#loglevel-열거형) | 열거형 | log level |
| [`LogRecord`](#logrecord-구조체) | 구조체 | 콜백에 전달되는 log 한 줄 |
| [`LogCallback`](#set_log_callback-함수) | 별칭 | 콜백 함수의 타입 |
| [`set_log_level()`](#set_log_level-함수) | 함수 | 콘솔 sink의 최소 level |
| [`set_log_to_console()`](#set_log_to_console-함수) | 함수 | 콘솔 sink 사용 여부 |
| [`set_log_to_file()`](#set_log_to_file-함수) | 함수 | 파일 sink 사용 여부 |
| [`set_log_directory()`](#set_log_directory-함수) | 함수 | log 파일을 기록할 폴더 |
| [`flush_log()`](#flush_log-함수) | 함수 | 남은 log 기록 |
| [`set_log_callback()`](#set_log_callback-함수) | 함수 | log를 출력할 애플리케이션의 콜백 |

이 문서의 열거형 값은 바뀌지 않으며, 추가되는 값은 다음 번호를 사용합니다.

---

## `LogLevel` 열거형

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

level마다 SDK가 남기는 줄은 [8.1 Sink](../08_cpp_logging.md#1-sink)에 있습니다.

---

## `LogRecord` 구조체

[`set_log_callback()`](#set_log_callback-함수) 함수로 설정한 콜백에 전달되는 log 한 줄입니다.

| 필드 | 타입 | 설명 |
|---|---|---|
| `level` | [`LogLevel`](#loglevel-열거형) | log 줄의 level |
| `time` | `std::chrono::system_clock::time_point` | 사건이 발생한 시각 |
| `logger` | `std::string` | 왼손: `aidin_hand2.left`<br>오른손: `aidin_hand2.right`<br>특정 로봇 핸드와 관계없는 줄: `aidin_hand2` |
| `code` | `std::uint16_t` | [`error_code`](types_error.md#error_code-네임스페이스) 네임스페이스의 error code<br>error code가 없는 줄: `0` |
| `message` | `std::string` | log 줄의 본문<br>콘솔과 log 파일에서 앞에 붙는 `[left] [E404] ` 제외 |

---

## `set_log_level()` 함수

```cpp
void set_log_level(LogLevel level);
```

**Parameters**     ｜ `level`: 콘솔 sink의 최소 level. 기본값은 `Info`

---

## `set_log_to_console()` 함수

```cpp
void set_log_to_console(bool enabled);
```

**Parameters**     ｜ `enabled`: 콘솔 sink(`stderr`) 사용 여부. 기본값은 `true`

---

## `set_log_to_file()` 함수

```cpp
void set_log_to_file(bool enabled);
```

**Parameters**     ｜ `enabled`: 파일 sink 사용 여부. 기본값은 `true`<br>
**Notes**          ｜ 폴더에 기록할 수 없으면 SDK가 warning log를 남기고 파일 기록을 멈추며, `set_log_to_file()`·
[`set_log_directory()`](#set_log_directory-함수) 함수를 다시 호출하면 파일 기록을 다시 시작합니다. 파일 이름과 폴더 크기 한도는
[8.2 파일 sink](../08_cpp_logging.md#2-파일-sink)에 있습니다

---

## `set_log_directory()` 함수

```cpp
void set_log_directory(const std::string& path);
```

**Parameters**     ｜ `path`: log 파일을 쓰는 폴더. 기본값은 프로그램을 실행한 사용자의 `~/.aidin_hand/log`<br>
**Notes**          ｜ 폴더가 없으면 SDK가 폴더를 생성합니다. 실행 중에 폴더를 바꾸면 SDK는 다음 log 줄부터 새 폴더의 새 파일에 기록합니다

---

## `flush_log()` 함수

```cpp
void flush_log();
```

콘솔 sink와 파일 sink에 남은 log를 기록합니다. 호출 순서는 [8.6 종료](../08_cpp_logging.md#6-종료)에 있습니다.

---

## `set_log_callback()` 함수

```cpp
using LogCallback = std::function<void(const LogRecord&)>;

void set_log_callback(LogCallback callback);
```

콘솔 sink·파일 sink 설정과 관계없이 `Debug` 이상의 모든 log 줄을 콜백으로 출력합니다. 콜백은 하나만 설정할 수 있고,
`set_log_callback()` 함수를 다시 호출하면 새 콜백으로 교체합니다.

**Parameters**     ｜ `callback`: [`LogRecord`](#logrecord-구조체) 구조체를 인자로 하는 함수. `nullptr`이면 콜백 해제<br>
**Notes**          ｜ 콜백을 호출하는 스레드와 콜백 안에서 지켜야 할 것은
[8.3 콜백 sink](../08_cpp_logging.md#3-콜백-sink)에 있습니다
