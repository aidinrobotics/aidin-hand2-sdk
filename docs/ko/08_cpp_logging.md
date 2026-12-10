[← AIDIN Hand Gen2 SDK](../../README.ko.md) | [English](../en/08_cpp_logging.md) | 한국어

# C++ 로깅

logging은 SDK가 남기는 log를 콘솔·파일·콜백 세 곳으로 출력하는 기능입니다. 이 문서는 세 sink를
설정하는 방법과 log 한 줄을 읽는 방법을 설명합니다. state와 diagnostics를 읽는 방법은
[C++ 사용 가이드](06_cpp_usage_guide.md#7-handstate)에 있습니다.

## 목차

&nbsp;&nbsp;[**1. Sink**](#1-sink)<br>
&nbsp;&nbsp;[**2. 파일 sink**](#2-파일-sink)<br>
&nbsp;&nbsp;[**3. 콜백 sink**](#3-콜백-sink)<br>
&nbsp;&nbsp;[**4. 설정 시점**](#4-설정-시점)<br>
&nbsp;&nbsp;[**5. Log 기록**](#5-log-기록)<br>
&nbsp;&nbsp;[**6. 종료**](#6-종료)<br>
&nbsp;&nbsp;[**7. 전체 예제**](#7-전체-예제)

## 1. Sink

SDK가 남기는 log 한 줄은 세 곳으로 동시에 출력되고, 이 출력 대상을 sink라고 합니다. 줄마다 중요도(level)가
있고, sink는 자기 level 이상의 줄만 받습니다.

| Sink | 출력되는 곳 | 쓰는 경우 | 기본값 | Level |
|---|---|---|---|---|
| 콘솔 | 터미널(`stderr`) | 실행 중에 바로 볼 때 | 사용 | `Info`. 변경 가능 |
| 파일 | log 파일 | 실행이 끝난 뒤 원인을 찾을 때 | 사용 | `Debug` 고정 |
| 콜백 | 애플리케이션의 콜백 | 애플리케이션 logger나 ROS 2 logging으로 전달할 때 | 미등록 | `Debug` 고정 |

level과 SDK가 그 level로 남기는 줄은 다음과 같습니다. 아래로 갈수록 중요합니다.

| Level | SDK가 이 level로 남기는 것 |
|---|---|
| `Debug` | 애플리케이션 코드 밖에 원인이 있어 실패한 호출과 그 순간의 Diagnostics 표<br>CAN socket을 열고 닫은 기록 |
| `Info` | 호출 결과와 Connection Info<br>연결 대기<br>호밍 단계<br>액추에이터 오류 해제<br>촉각 bias 적용<br>로봇 핸드가 준비되지 않아 거부된 `set_*()` 호출 |
| `Warn` | 운전 중 액추에이터 오류와 횟수<br>오지 않거나 수신이 끊긴 데이터<br>느려진 제어·통신 루프<br>호밍 실패<br>잘못된 인자나 파기한 hand로 거부된 `set_*()` 호출 |
| `Critical` | `Faulted`가 된 사건과 Diagnostics 표<br>`clear_fault()` 실패<br>프로그램이 끝날 때 송신한 stop |

SDK는 `Trace`·`Error` level로 남기는 줄이 없습니다.

다음은 콘솔 sink의 level을 낮추고 출력을 끄는 예입니다.

```cpp
namespace ah2 = aidin_hand2;

ah2::set_log_level(ah2::LogLevel::Debug);   // 콘솔 sink에만 적용됩니다
ah2::set_log_to_console(false);             // 콘솔 출력을 끕니다
```

[`set_log_level()`](07_cpp_api_reference/logging.md#set_log_level-함수) 함수에 [`LogLevel`](07_cpp_api_reference/logging.md#loglevel-열거형) 열거형의 `Off`를 전달해도 콘솔 출력이
멈추지만, `set_log_level()` 함수를 다시 호출하면 다시 나옵니다. 계속 꺼 두려면
[`set_log_to_console()`](07_cpp_api_reference/logging.md#set_log_to_console-함수) 함수에 `false`를 전달하십시오.

## 2. 파일 sink

파일 sink는 `Debug` 이상의 모든 줄을 log 파일에 남깁니다.

| 항목 | 값 |
|---|---|
| 폴더 | 프로그램을 실행한 사용자의 `~/.aidin_hand/log`. [`set_log_directory()`](07_cpp_api_reference/logging.md#set_log_directory-함수)로 변경 |
| 파일 | 실행마다 하나. 첫 줄을 남길 때 생성 |
| 파일 이름 | `<program>_<YYYYmmdd-HHMMSS>_<pid>.log`. 1 GiB를 넘으면 `_2`, `_3`을 붙인 다음 파일 |
| 폴더 크기 | 디스크 용량의 10%와 4 GiB 중 작은 값. 넘으면 첫 파일을 만들 때 끝난 실행의 파일을 오래된 것부터 삭제 |
| Flush | `Warn` 이상은 즉시. `Info` 이하는 약 1초 주기 |

다음은 폴더를 바꾸는 예와 log 파일을 끄는 예입니다.

```cpp
ah2::set_log_directory("/var/log/my_robot");   // 이 폴더에 실행마다 파일을 만듭니다
ah2::set_log_to_file(false);                   // log 파일을 쓰지 않습니다
```

기본 폴더가 아닌 곳을 사용하려면 배포 과정에서 폴더를 미리 만들고 쓰기 권한을 부여하십시오. 폴더가 없으면 SDK가
만들지만, 상위 폴더에 쓰기 권한이 있어야 합니다. 다음은 `robot` 사용자가 쓸 수 있는 `/var/log/my_robot` 폴더를 만드는 예입니다.

```bash
sudo install -d -o robot -g robot -m 0750 /var/log/my_robot
```

오래 보관해야 하는 파일은 폴더 크기 한도에 걸리기 전에 밖으로 옮기십시오.

> [!WARNING]
> 폴더에 쓸 수 없으면 `log file off, cannot write in <folder> (<reason>)` warning 한 줄을 남기고
> 파일 기록을 멈춥니다. 콘솔까지 꺼 두고 콜백도 등록하지 않았다면 아무 신호도 남지 않습니다. 프로그램을
> 실행한 뒤 파일이 생겼는지, 커지고 있는지 확인하십시오.

## 3. 콜백 sink

콜백은 log 한 줄을 [`LogRecord`](07_cpp_api_reference/logging.md#logrecord-구조체) 구조체로 받습니다. 다음은 받은 줄을 애플리케이션 logger로 전달하는 예입니다.

```cpp
ah2::set_log_callback([](const ah2::LogRecord& record) {
  app_logger.write(map_level(record.level), record.logger, record.code, record.message);
});
```

| `LogRecord` 필드 | 타입 | 내용 |
|---|---|---|
| `level` | [`LogLevel`](07_cpp_api_reference/logging.md#loglevel-열거형) | 이 줄의 level |
| `time` | `std::chrono::system_clock::time_point` | 일이 일어난 시각 |
| `logger` | `std::string` | `aidin_hand2.left`나 `aidin_hand2.right`. 한 로봇 핸드에 속하지 않는 줄은 `aidin_hand2` |
| `code` | `std::uint16_t` | error code. error code가 없는 줄은 `0` |
| `message` | `std::string` | 본문. 콘솔과 log 파일이 앞에 붙이는 `[left] [E404] `는 제외 |

콜백은 하나만 등록됩니다. 다시 호출하면 교체되고, `nullptr`을 전달하면 해제됩니다.

콜백은 log를 남긴 스레드에서 동기적으로 호출됩니다. 콜백 안에서는 다음을 지키십시오.

- 오래 걸리는 일(block I/O, 잠금 대기)을 하지 말고, 아래처럼 queue에 추가한 뒤 즉시 반환하십시오.
- SDK 함수를 호출하지 마십시오.
- 예외를 밖으로 던지지 마십시오.

다음은 받은 줄을 queue에 넣고 즉시 반환하는 예입니다.

```cpp
ah2::set_log_to_console(false);
ah2::set_log_callback([&queue](const ah2::LogRecord& record) noexcept {
  queue.try_push(record);
});
```

콜백이 늦게 반환하면 SDK가 제어·통신 루프의 사건 일부를 log에 남기지 못하고
`<count> realtime events dropped (event ring full)` warning을 남깁니다.

## 4. 설정 시점

sink는 [`create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate)보다 먼저 결정하십시오.
그러지 않으면 `create()` 함수가 남기는 warning(`disabled_actuators` 필드의 범위 밖 인덱스)이 원하는 곳에 남지 않습니다.

다음은 세 sink를 모두 정한 뒤 hand를 만드는 순서입니다.

```cpp
ah2::set_log_level(ah2::LogLevel::Info);
ah2::set_log_directory("/var/log/my_robot");
ah2::set_log_callback(callback);

ah2::Hand hand = manager.create(config);
hand.connect();
```

logging 설정 함수는 실행 중에도 호출할 수 있고, 바뀐 설정은 다음 log 줄부터 적용됩니다.

## 5. Log 기록

다음은 SDK가 남긴 log 두 줄의 예입니다.

```text
[1764748800.123456789] [aidin_hand2] [info]     [left] homing complete, home position established
[1764748800.223456789] [aidin_hand2] [critical] [left] [E403] communication lost (no position, velocity, current, status)
```

log 한 줄은 다음 조각으로 이루어집니다.

| 부분 | 설명 |
|---|---|
| `[epoch.nanosecond]` | 일이 일어난 시각(wall clock) |
| `[aidin_hand2]` | logger 이름 |
| `[info]` | level. 콘솔 sink는 10칸 정렬과 색 표시 |
| `[left]` | 로봇 핸드 좌우 구분. 한 로봇 핸드에 속한 줄에만 표시 |
| `[E404]` | error code. [오류 메시지](13_error_messages.md)에 원인과 조치가 있는 줄에만 표시 |
| message | 본문 |

제어·통신 루프가 알린 사건의 줄은 시각이 더 늦은 다른 줄보다 뒤에 기록될 수 있습니다. 순서는
`[epoch.nanosecond]` 시각으로 판단하십시오.

[`connect()`](07_cpp_api_reference/hand.md#handconnect) 함수가 성공하면 info level로 여러 줄짜리 Connection
Info를 남깁니다. 이 실행에 사용한 설정과 제어·통신 루프에 실제로 적용된 실행 환경을 한 곳에서 확인할 수 있습니다.
다음은 Connection Info의 message 부분입니다.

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
| `side`·`model`·`interface` | `HandConfig`의 `hand_side`·`hand_model`·`interface_name` 필드 |
| `rate` | 제어·통신 루프의 주기. 500 Hz로 고정 |
| `mode` | `connection_mode` 필드 |
| `safety` | `actuator_safety_policy`·`tactile_safety_policy` 필드 |
| `auto_home` | `auto_home` 필드 |
| `scheduler` | 제어·통신 루프의 `SCHED_FIFO` 우선순위. 권한이 없으면 `SCHED_OTHER` |
| `cpu` | 제어·통신 루프가 실행 중인 CPU |
| `affinity` | 제어·통신 루프가 실행될 수 있는 CPU 목록(`0-7`, `2` 형식). `rt_cpu_affinity` 필드로 고정했으면 그 CPU 하나 |
| `memory` | 제어·통신 루프의 메모리를 잠갔으면 `locked`, 못 했으면 `not locked` |
| `actuators` | 전체 액추에이터 수 |
| `disabled` | `disabled_actuators` 필드로 끈 액추에이터 수 |
| `errors` | 연결 시점에 오류를 보고한 액추에이터 수 |
| `sdk` | SDK 버전 |

로봇 핸드가 `Faulted` 상태가 되면 SDK는 critical 줄 하나에 원인과 그 순간의 Diagnostics 표를 함께 남깁니다. 다음은 이번
운전에서 3번째 액추에이터 오류가 생겨 `Faulted`가 된 기록의 message 부분입니다.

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
| `alert`·`lifecycle`·`homing`·`rejected` | `Diagnostics`의 `alert`·`lifecycle`·`homing_state`·`rejected_command_count` 필드 |
| `counted` | 이번 운전에서 센 액추에이터 오류(액추에이터 번호와 오류, 센 순서). 없으면 이 행은 생략 |
| `loop` | `loop_health` 필드 |
| actuator 표 | 액추에이터마다 `enabled`·`issue`·error code. `disabled_actuators` 필드에 지정한 액추에이터는 `disabled` |
| frame 표 | 데이터 종류마다 기록을 남긴 로봇 핸드의 CAN ID, `comms_health` 필드의 상태와 주기(ms). 주기 값이 없으면 `-`. 송신 데이터 `command`의 id는 `-` |

애플리케이션 코드 밖에 원인이 있어 실패한 호출은, 로봇 핸드가 `Faulted` 상태가 되지 않았으면 예외와 같은
문구 아래에 실패한 순간의 Diagnostics 표를 debug level로 남깁니다.

`set_*()` 함수와 `reset_tactile_bias()` 함수가 거부되면 SDK가 사유를 log에 남깁니다([6.9.2 거부](06_cpp_usage_guide.md#92-거부)).
다음은 거부된 호출이 남긴 줄의 예입니다.

```text
[left] [E205] cannot set command: not homed
[left] [E204] cannot set command: not running (4999 more since the last line)
```

같은 함수가 같은 error code로 10초 안에 다시 거부되면 SDK는 줄을 남기지 않고 횟수를 셉니다. 10초가 지난 뒤
처음 남기는 줄 끝에 `(<N> more since the last line)`을 붙이고, `<N>`은 그동안 남기지 않은 횟수입니다. 허용된
호출은 log를 남기지 않습니다.

함수가 던진 예외는 콘솔의 기본 level에서 보이지 않으므로, 애플리케이션의 log에 `what()` 함수를 한 번
남기십시오. [`Exception::what()`](07_cpp_api_reference/types_error.md#exception-클래스) 함수에도 error code가
들어 있어서, SDK log에서 같은 error code의 줄과 대조할 수 있습니다. 다음은 예외의 `what()` 값을 애플리케이션 log에 남기는 예입니다.

```cpp
try {
  // SDK 호출
} catch (const ah2::Exception& error) {
  app_logger.error("SDK {}", error.what());
}
```

error code별 원인과 조치는 [오류 메시지](13_error_messages.md)에 있습니다.

> [!IMPORTANT]
> 안전 판단은 log에 의존하지 말고 [`Diagnostics`](06_cpp_usage_guide.md#8-diagnostics) 구조체의 `alert`·`lifecycle`
> 필드와 [액추에이터 상태](06_cpp_usage_guide.md#85-액추에이터-상태)를 직접 확인하십시오. SDK 밖에 둔 안전 회로도
> 마찬가지입니다.

## 6. 종료

종료는 로봇 핸드를 먼저 정지시키고 log를 flush하는 순서입니다. 호출은 다음 두 줄입니다.

```cpp
manager.destroy_all();   // Running인 hand는 stop을 확인하고 연결을 끊습니다
ah2::flush_log();
```

[`flush_log()`](07_cpp_api_reference/logging.md#flush_log-함수)는 로봇 핸드를 정지시키는 함수가
아닙니다. 순서를 바꾸지 마십시오. 파기하지 않고 프로그램이 끝나는 경우의 동작은
[6.10 프로그램 종료](06_cpp_usage_guide.md#10-프로그램-종료)에 있습니다.

## 7. 전체 예제

다음은 세 sink를 모두 설정하고 예외까지 남긴 뒤 순서대로 종료하는 예입니다.

```cpp
#include <iostream>
#include <string>
#include <aidin_hand2/aidin_hand2.hpp>

namespace ah2 = aidin_hand2;

// ------------------------------ Application ---------------------------------
// 이 예제는 log를 표준 출력에 출력합니다. application logger로 전달하려면
// level을 그 logger의 level로 변환해 전달하십시오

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

  manager.destroy_all();   // 로봇 핸드를 정지시키고 연결을 끊습니다
  ah2::flush_log();        // 남은 log를 기록합니다
  return exit_code;
}
```

`manager`를 `try` 밖에 선언한 이유는 예외로 빠져나온 경로에서도 종료 순서를 지키기 위해서입니다.
`manager`의 소멸자에 맡기면 [`flush_log()`](07_cpp_api_reference/logging.md#flush_log-함수) 함수가 로봇 핸드 종료보다 먼저 실행됩니다.
