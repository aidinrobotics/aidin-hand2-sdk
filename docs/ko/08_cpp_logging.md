[← AIDIN Hand Gen2 SDK](../../README.ko.md) | [English](../en/08_cpp_logging.md) | 한국어

# C++ 로깅

logging은 SDK가 남기는 log를 콘솔·파일·콜백 3곳으로 출력하는 기능입니다. 이 문서는 sink 3개를
설정하는 방법과 log 한 줄을 읽는 방법을 설명합니다. `HandState`·`Diagnostics` 구조체를 읽는 방법은
[6.7 HandState](06_cpp_usage_guide.md#7-handstate)와 [6.8 Diagnostics](06_cpp_usage_guide.md#8-diagnostics)에 있습니다.

## 목차

&nbsp;&nbsp;[**1. Sink**](#1-sink)<br>
&nbsp;&nbsp;[**2. 파일 sink**](#2-파일-sink)<br>
&nbsp;&nbsp;[**3. 콜백 sink**](#3-콜백-sink)<br>
&nbsp;&nbsp;[**4. 설정 시점**](#4-설정-시점)<br>
&nbsp;&nbsp;[**5. Log 기록**](#5-log-기록)<br>
&nbsp;&nbsp;[**6. 종료**](#6-종료)<br>
&nbsp;&nbsp;[**7. 전체 예제**](#7-전체-예제)

## 1. Sink

SDK가 남기는 log 한 줄은 콘솔·파일·콜백 3곳의 sink로 동시에 출력됩니다. log 줄마다 중요도(level)가
있고, 각 sink는 sink에 설정된 level 이상의 줄만 출력합니다.

| Sink | 출력되는 곳 | 쓰는 경우 | 기본값 | Level |
|---|---|---|---|---|
| 콘솔 | 터미널(`stderr`) | 실행 중에 log를 바로 확인할 때 | 사용 | `Info`<br>변경 가능 |
| 파일 | log 파일 | 실행이 끝난 뒤 원인을 찾을 때 | 사용 | `Debug` 고정 |
| 콜백 | 애플리케이션의 콜백 | 애플리케이션 logger나 ROS 2 logging으로 출력할 때 | 미설정 | `Debug` 고정 |

SDK가 level별로 남기는 log는 다음과 같습니다. 표의 아래 행일수록 level이 높습니다.

| Level | SDK가 남기는 log |
|---|---|
| `Debug` | 애플리케이션 코드 밖에 원인이 있는 호출 실패와 실패한 순간의 Diagnostics 표<br>CAN socket을 열고 닫은 기록 |
| `Info` | 호출 결과와 Connection Info<br>연결 대기<br>호밍 단계<br>액추에이터 오류 해제<br>촉각 bias 적용<br>lifecycle이나 호밍 상태 때문에 거부된 `set_*()` 호출 |
| `Warn` | `Running` 상태의 액추에이터 오류와 횟수<br>수신 상태가 `Inactive`·`Lost`인 데이터<br>`period_ms` 필드 값이 3 ms 이상인 제어·통신 루프<br>호밍 실패<br>인자 값이나 파기된 `HandCore` 객체 때문에 거부된 `set_*()` 호출 |
| `Critical` | `Faulted` 상태로 전환한 사건과 Diagnostics 표<br>`clear_fault()` 함수 실패<br>프로그램이 끝날 때 송신한 stop |

SDK는 `Trace`·`Error` level의 log를 남기지 않습니다.

다음은 콘솔 sink의 level을 낮추고 출력을 끄는 예입니다.

```cpp
namespace ah2 = aidin_hand2;

ah2::set_log_level(ah2::LogLevel::Debug);   // 콘솔 sink에만 적용됩니다
ah2::set_log_to_console(false);             // 콘솔 출력을 끕니다
```

[`set_log_level()`](07_cpp_api_reference/logging.md#set_log_level-함수) 함수에 [`LogLevel`](07_cpp_api_reference/logging.md#loglevel-열거형) 열거형의 `Off`를 전달해도 콘솔 출력이
멈추지만, `set_log_level()` 함수에 다른 level을 전달하면 콘솔 출력이 다시 시작됩니다. 콘솔 출력을 계속 끄려면
[`set_log_to_console()`](07_cpp_api_reference/logging.md#set_log_to_console-함수) 함수에 `false`를 전달하십시오.

## 2. 파일 sink

파일 sink는 `Debug` 이상의 모든 줄을 log 파일에 남깁니다.

| 항목 | 값 |
|---|---|
| 폴더 | 프로그램을 실행한 사용자의 `~/.aidin_hand/log`<br>[`set_log_directory()`](07_cpp_api_reference/logging.md#set_log_directory-함수) 함수로 변경 |
| 파일 | 실행마다 1개<br>첫 줄을 남길 때 생성 |
| 파일 이름 | `<program>_<YYYYmmdd-HHMMSS>_<pid>.log`<br>1 GiB 초과: `_2`, `_3`을 붙인 다음 파일 |
| 폴더 크기 | 디스크 용량의 10%와 4 GiB 중 작은 값<br>초과: 실행의 첫 파일을 생성할 때 종료된 실행의 파일을 오래된 순서로 삭제 |
| Flush | `Warn` 이상: 즉시<br>`Info` 이하: 약 1 s 주기 |

다음은 log 폴더를 바꾸는 예와 log 파일 기록을 끄는 예입니다.

```cpp
ah2::set_log_directory("/var/log/my_robot");   // 이 폴더에 실행마다 파일을 만듭니다
ah2::set_log_to_file(false);                   // log 파일을 쓰지 않습니다
```

기본 폴더가 아닌 폴더를 사용하려면 배포 과정에서 폴더를 미리 생성하고 프로그램을 실행하는 사용자에게 쓰기 권한을
부여하십시오. SDK는 지정한 폴더가 없으면 폴더를 생성하며, 폴더를 생성하려면 상위 폴더에 쓰기 권한이 있어야 합니다.
다음은 `robot` 사용자가 쓸 수 있는 `/var/log/my_robot` 폴더를 생성하는 예입니다.

```bash
sudo install -d -o robot -g robot -m 0750 /var/log/my_robot
```

오래 보관해야 하는 log 파일은 폴더 크기가 한도를 초과하기 전에 다른 폴더로 옮기십시오.

> [!WARNING]
> SDK는 log 폴더에 쓸 수 없으면 `log file off, cannot write in <folder> (<reason>)` warning log를 남기고
> 파일 기록을 멈춥니다. 콘솔 출력을 끄고 콜백을 설정하지 않았으면 `log file off` warning log도 출력되지 않습니다. 프로그램을
> 실행한 뒤 log 파일이 생성되고 크기가 늘어나는지 확인하십시오.

## 3. 콜백 sink

SDK는 log 한 줄마다 [`LogRecord`](07_cpp_api_reference/logging.md#logrecord-구조체) 구조체를 인자로 콜백을 호출합니다.
다음은 콜백에서 `LogRecord` 구조체의 필드를 애플리케이션 logger로 출력하는 예입니다.

```cpp
ah2::set_log_callback([](const ah2::LogRecord& record) {
  app_logger.write(map_level(record.level), record.logger, record.code, record.message);
});
```

| 필드 | 타입 | 설명 |
|---|---|---|
| `level` | [`LogLevel`](07_cpp_api_reference/logging.md#loglevel-열거형) | log 줄의 level |
| `time` | `std::chrono::system_clock::time_point` | 사건이 발생한 시각 |
| `logger` | `std::string` | 왼손: `aidin_hand2.left`<br>오른손: `aidin_hand2.right`<br>로봇 핸드에 속하지 않는 줄: `aidin_hand2` |
| `code` | `std::uint16_t` | error code<br>error code가 없는 줄: `0` |
| `message` | `std::string` | log 줄의 본문<br>콘솔과 log 파일의 줄 앞에 붙는 `[left] [E404] ` 제외 |

콜백은 1개만 설정됩니다. [`set_log_callback()`](07_cpp_api_reference/logging.md#set_log_callback-함수) 함수를 다시
호출하면 콜백이 교체되고, `nullptr`을 전달하면 콜백이 해제됩니다.

SDK는 log를 남긴 스레드에서 콜백을 동기적으로 호출합니다. 콜백 안에서는 다음을 지키십시오.

- blocking I/O나 잠금 대기를 하지 말고, `LogRecord` 구조체를 queue에 추가한 뒤 즉시 반환하십시오.
- SDK 함수를 호출하지 마십시오.
- 콜백 밖으로 예외를 던지지 마십시오.

다음은 콘솔 출력을 끄고, 콜백에서 `LogRecord` 구조체를 queue에 추가한 뒤 즉시 반환하는 예입니다.

```cpp
ah2::set_log_to_console(false);
ah2::set_log_callback([&queue](const ah2::LogRecord& record) noexcept {
  queue.try_push(record);
});
```

콜백이 늦게 반환하면 SDK는 제어·통신 루프가 감지한 사건 일부를 log에 남기지 못하고,
`<count> realtime events dropped (event ring full)` warning log를 남깁니다.

## 4. 설정 시점

[`create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate) 함수는 `disabled_actuators` 필드에 범위 밖
인덱스가 있으면 warning log를 남기므로, sink는 `create()` 함수를 호출하기 전에 설정하십시오.

다음은 sink 3개를 설정한 뒤 `Hand` 객체를 생성하고 연결하는 예입니다.

```cpp
ah2::set_log_level(ah2::LogLevel::Info);
ah2::set_log_directory("/var/log/my_robot");
ah2::set_log_callback(callback);

ah2::Hand hand = manager.create(config);
hand.connect();
```

logging 설정 함수는 실행 중에도 호출할 수 있고, 바뀐 설정은 다음 log 줄부터 적용됩니다.

## 5. Log 기록

다음은 SDK가 남긴 log 2줄의 예입니다.

```text
[1764748800.123456789] [aidin_hand2] [info]     [left] homing complete, home position established
[1764748800.223456789] [aidin_hand2] [critical] [left] [E403] communication lost (no position (0x221), velocity (0x222), current (0x223), status (0x224))
```

log 한 줄은 다음 부분으로 이루어집니다.

| 부분 | 설명 |
|---|---|
| `[epoch.nanosecond]` | 사건이 발생한 시각(wall clock) |
| `[aidin_hand2]` | logger 이름 |
| `[info]` | level<br>콘솔: 10칸 정렬, level별 색 |
| `[left]` | 로봇 핸드 좌우 구분<br>로봇 핸드에 속한 줄에만 표시 |
| `[E404]` | error code<br>error code가 있는 줄에만 표시<br>원인과 조치: [13. 오류 메시지와 조치](13_error_messages.md) |
| message | 본문 |

제어·통신 루프가 감지한 사건의 줄은 시각이 더 늦은 다른 줄보다 뒤에 기록될 수 있습니다. 사건의 순서는
`[epoch.nanosecond]` 시각으로 판단하십시오.

[`connect()`](07_cpp_api_reference/hand.md#handconnect) 함수가 성공하면 SDK가 여러 줄의 Connection Info를 info
log로 남깁니다. Connection Info는 [`HandConfig`](07_cpp_api_reference/types_config.md#handconfig-구조체) 구조체의 설정
값과 제어·통신 루프에 적용된 실행 환경을 포함합니다. 다음은 Connection Info의 message 부분입니다.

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

| 행 | 설명 |
|---|---|
| `side`·`model`·`interface` | `HandConfig` 구조체의 `hand_side`·`hand_model`·`interface_name` 필드 |
| `rate` | 제어·통신 루프의 주기<br>500 Hz 고정 |
| `mode` | `connection_mode` 필드 |
| `safety` | `actuator_safety_policy`·`tactile_safety_policy` 필드 |
| `auto_home` | `auto_home` 필드 |
| `scheduler` | 제어·통신 루프의 `SCHED_FIFO` 우선순위<br>권한이 없는 경우: `SCHED_OTHER` |
| `cpu` | 제어·통신 루프가 실행 중인 CPU |
| `affinity` | 제어·통신 루프가 실행될 수 있는 CPU 목록(`0-7`, `2` 형식)<br>`rt_cpu_affinity` 필드로 고정한 경우: 고정한 CPU 1개 |
| `memory` | 제어·통신 루프의 메모리 잠금<br>잠근 경우: `locked`<br>잠그지 못한 경우: `not locked` |
| `actuators` | 전체 액추에이터 수 |
| `disabled` | `disabled_actuators` 필드에 지정한 액추에이터 수 |
| `errors` | 연결 시점에 오류를 보고한 액추에이터 수 |
| `sdk` | SDK 버전 |

로봇 핸드가 `Faulted` 상태로 전환하면 SDK는 전환 원인과 전환한 순간의 Diagnostics 표를 critical log 한 줄로 남깁니다.
다음은 `Running` 상태에서 센 액추에이터 오류가 3번째가 되어 `Faulted` 상태로 전환한 log의 message 부분입니다.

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

| 행 | 설명 |
|---|---|
| `alert`·`lifecycle`·`homing`·`rejected` | `Diagnostics` 구조체의 `alert`·`lifecycle`·`homing_state`·`rejected_command_count` 필드 |
| `counted` | `Running` 상태에서 센 액추에이터 오류(액추에이터 인덱스와 오류, 센 순서)<br>센 오류가 없는 경우: 행 생략 |
| `loop` | `loop_health` 필드 |
| actuator 표 | 액추에이터마다 `enabled`·`issue`·`actuator_error_code` 필드<br>`disabled_actuators` 필드에 지정한 액추에이터: `disabled` |
| frame 표 | 데이터 종류마다 로봇 핸드의 CAN ID, `comms_health` 필드의 상태와 주기(ms)<br>주기 값이 NaN인 경우: `-`<br>송신 데이터 `command`의 id: `-` |

애플리케이션 코드 밖에 원인이 있는 호출 실패에서 로봇 핸드가 `Faulted` 상태로 전환하지 않았으면, SDK는 예외와 같은
문구와 실패한 순간의 Diagnostics 표를 debug log로 남깁니다.

`set_*()`·`reset_tactile_bias()` 함수가 요청을 거부하면 SDK가 거부 사유를 log에 남깁니다([6.9.2 거부](06_cpp_usage_guide.md#92-거부)).
다음은 거부된 호출에 대해 SDK가 남긴 log의 예입니다.

```text
[left] [E205] cannot set command: not homed
[left] [E204] cannot set command: not running (4999 more since the last line)
```

같은 함수가 같은 error code로 10 s 안에 다시 거부되면 SDK는 log를 남기지 않고 거부 횟수를 셉니다. 10 s가 지난 뒤
처음 남기는 log 끝에 `(<N> more since the last line)`을 붙이며, `<N>`은 log를 남기지 않은 거부 횟수입니다. SDK는
허용된 호출에 대해 log를 남기지 않습니다.

SDK 함수가 던진 예외는 콘솔 sink의 기본 level에서 출력되지 않으므로, 예외의 `what()` 함수가 반환하는 문자열을
애플리케이션 log에 한 번 남기십시오. [`Exception::what()`](07_cpp_api_reference/types_error.md#exception-클래스) 함수가
반환하는 문자열에도 error code가 있으므로, SDK log에서 같은 error code의 줄과 대조할 수 있습니다. 다음은 예외의
`what()` 함수가 반환하는 문자열을 애플리케이션 log에 남기는 예입니다.

```cpp
try {
  // SDK 호출
} catch (const ah2::Exception& error) {
  app_logger.error("SDK {}", error.what());
}
```

error code별 원인과 조치는 [13. 오류 메시지와 조치](13_error_messages.md)에 있습니다.

> [!IMPORTANT]
> 안전 판단은 log에 의존하지 말고 [`Diagnostics`](06_cpp_usage_guide.md#8-diagnostics) 구조체의 `alert`·`lifecycle`
> 필드와 [액추에이터 상태](06_cpp_usage_guide.md#85-액추에이터-상태)를 직접 확인하십시오. SDK 밖에 둔 안전 회로도
> log에 의존하지 않게 구성하십시오.

## 6. 종료

프로그램을 종료할 때는 [`destroy_all()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy_all) 함수로 stop을
확인하고 연결을 끊은 뒤 log를 flush합니다. 호출은 다음 2줄입니다.

```cpp
manager.destroy_all();   // Running 상태인 로봇 핸드는 stop을 확인한 뒤 연결을 끊습니다
ah2::flush_log();
```

[`flush_log()`](07_cpp_api_reference/logging.md#flush_log-함수) 함수는 남은 log를 기록하며 로봇 핸드에 stop을
송신하지 않습니다. `flush_log()` 함수는 `destroy_all()` 함수 뒤에 호출하십시오. 파기하지 않고 프로그램이 끝나는 경우의
동작은 [6.10 프로그램 종료](06_cpp_usage_guide.md#10-프로그램-종료)에 있습니다.

## 7. 전체 예제

다음은 sink 3개를 설정하고, 예외의 `what()` 함수가 반환하는 문자열을 애플리케이션 log에 남긴 뒤,
[`destroy_all()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy_all) →
[`flush_log()`](07_cpp_api_reference/logging.md#flush_log-함수) 순서로 종료하는 예입니다.

```cpp
#include <iostream>
#include <string>
#include <aidin_hand2/aidin_hand2.hpp>

namespace ah2 = aidin_hand2;

// ------------------------------ Application ---------------------------------
// 이 예제는 log를 표준 출력에 출력합니다. 애플리케이션 logger로 출력하려면
// level을 애플리케이션 logger의 level로 변환하십시오

void app_log(ah2::LogLevel level, const std::string& logger, const std::string& message)
{
  std::cout << "[app] [" << static_cast<int>(level) << "] [" << logger << "] " << message << '\n';
}

// -------------------------------- Logging -----------------------------------

int main()
{
  // sink는 create()보다 먼저 결정합니다
  ah2::set_log_level(ah2::LogLevel::Info);                   // 콘솔 sink에만 적용
  ah2::set_log_directory("/var/log/my_robot");               // Debug 이상 전부, 실행마다 파일 하나
  ah2::set_log_callback([](const ah2::LogRecord& record) noexcept {
    app_log(record.level, record.logger, record.message);    // 즉시 반환합니다
  });

  ah2::HandManager manager;
  int exit_code = 0;

  try {
    ah2::HandConfig config{"can0", ah2::HandSide::Left, ah2::HandModel::Gen2};
    ah2::Hand hand = manager.create(config);
    hand.connect();
    hand.run();

    // 제어 코드

  } catch (const ah2::Exception& error) {
    // error code가 붙은 what()을 애플리케이션 log에 남깁니다
    app_log(ah2::LogLevel::Error, "app", error.what());
    exit_code = 1;
  }

  manager.destroy_all();   // stop을 확인한 뒤 연결을 끊습니다
  ah2::flush_log();        // 남은 log를 기록합니다
  return exit_code;
}
```

`HandManager` 객체(`manager`)를 `try` 밖에 선언하므로, 예외로 `try`를 빠져나와도 `destroy_all()` → `flush_log()`
순서로 종료합니다. `destroy_all()` 함수 대신 `HandManager` 객체의 소멸에 맡기면
`flush_log()` 함수가 `HandManager` 객체의 소멸보다 먼저 실행됩니다.
