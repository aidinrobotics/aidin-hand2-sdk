[← AIDIN Hand Gen2 SDK](../../README.ko.md) | [English](../en/08_cpp_logging.md) | 한국어

# C++ 로깅

logging은 SDK가 남기는 log를 console·file·callback 세 곳으로 보내는 기능입니다. 이 문서는 세 sink를
설정하는 방법과 log 한 줄을 읽는 방법을 설명합니다. state와 diagnostics를 읽는 방법은
[C++ 사용 가이드](06_cpp_usage_guide.md#7-handstate)에 있습니다.

## 목차

&nbsp;&nbsp;[**1. Sink**](#1-sink)<br>
&nbsp;&nbsp;[**2. File sink**](#2-file-sink)<br>
&nbsp;&nbsp;[**3. Callback sink**](#3-callback-sink)<br>
&nbsp;&nbsp;[**4. 설정 시점**](#4-설정-시점)<br>
&nbsp;&nbsp;[**5. Log 기록**](#5-log-기록)<br>
&nbsp;&nbsp;[**6. 종료**](#6-종료)<br>
&nbsp;&nbsp;[**7. 전체 예제**](#7-전체-예제)

## 1. Sink

SDK가 남기는 log 한 줄은 세 곳으로 동시에 전달되고, 이 전달 대상을 sink라고 합니다. 줄마다 중요도(level)가
있고, sink는 자기 level 이상의 줄만 받습니다.

| Sink | 전달되는 곳 | 쓰는 경우 | 기본값 | Level |
|---|---|---|---|---|
| console | 터미널(`stderr`) | 실행 중에 바로 볼 때 | 켜짐 | `Info`. 바꿀 수 있음 |
| file | log 파일 | 실행이 끝난 뒤 원인을 찾을 때 | 켜짐 | `Debug` 고정 |
| callback | 애플리케이션이 등록한 함수 | 애플리케이션 logger나 ROS 2 logging으로 넘길 때 | 없음 | `Debug` 고정 |

level과 SDK가 그 level로 남기는 줄은 다음과 같습니다. 위에서 아래로 갈수록 중요합니다.

| Level | SDK가 이 level로 남기는 것 |
|---|---|
| `Trace` | 없음 |
| `Debug` | 애플리케이션 코드 밖에 원인이 있는 실패(E3xx 이상)와 그 순간의 Diagnostics 표, CAN socket을 열고 닫은 기록 |
| `Info` | 호출 결과(`connect() succeeded` 등)와 Connection Info, 연결 대기, homing 단계, actuator 오류 해제, tactile bias 적용 |
| `Warn` | 운전 중 actuator 오류와 횟수, 빠지거나 끊긴 프레임, 느려진 제어·통신 루프, homing 실패, 값이 잘못돼 버린 명령 |
| `Error` | 없음 |
| `Critical` | `Faulted`가 된 사건과 Diagnostics 표, `clear_fault()` 실패, 프로그램이 끝날 때 보낸 quick stop |
| `Off` | 없음. console 출력을 끌 때 쓰는 값 |

console sink는 기본값 `Info`라 `Debug` 줄을 보여 주지 않고, file sink와 callback sink는 `Debug` 이상을 모두
받습니다.

다음은 console sink의 level을 낮추고 출력을 끄는 예입니다.

```cpp
namespace ah2 = aidin_hand2;

ah2::set_log_level(ah2::LogLevel::Debug);   // console sink에만 적용됩니다
ah2::set_log_to_console(false);             // console 출력을 끕니다
```

- [`set_log_level()`](07_cpp_api_reference/logging.md#set_log_level)은 console sink에만 적용됩니다.
- [`LogLevel`](07_cpp_api_reference/logging.md#enum-loglevel)의 `Off`로도 console 출력이 멈추지만,
  `set_log_level()`을 다시 호출하면 다시 나옵니다. 계속 꺼 두려면
  [`set_log_to_console()`](07_cpp_api_reference/logging.md#set_log_to_console)에 `false`를 넘기십시오.
- `Trace`는 SDK가 그 level로 남기는 줄이 없어 `Debug`와 같습니다.

## 2. File sink

file sink는 log를 파일로 남기는 sink입니다. 실행이 끝난 뒤 문제의 원인을 찾을 때 이 파일을 봅니다. console
기본 level에서는 보이지 않는 debug 줄(실패한 호출의 Diagnostics 표 등)도 모두 남습니다.

| 항목 | 값 |
|---|---|
| 폴더 | 프로그램을 실행한 사용자의 `~/.aidin_hand/log`. [`set_log_directory()`](07_cpp_api_reference/logging.md#set_log_directory)로 변경 |
| 파일 | 실행마다 하나. 첫 줄을 남길 때 만들어짐 |
| 파일 이름 | `<program>_<YYYYmmdd-HHMMSS>_<pid>.log`. 1 GiB를 넘으면 `_2`, `_3`을 붙인 다음 파일 |
| 폴더 크기 | 디스크 용량의 10%와 4 GiB 중 작은 값. 넘으면 끝난 실행의 파일을 오래된 것부터 지움 |
| Flush | `Warn` 이상은 즉시. 나머지는 약 1초 주기 |

- 오래된 파일은 실행이 첫 파일을 만들 때 지웁니다. 실행 중인 다른 프로그램의 파일은 지우지 않습니다.
- 같은 폴더를 여러 프로그램이 함께 써도 실행마다 파일이 따로 생깁니다.

다음은 폴더를 바꾸는 예와 log 파일을 끄는 예입니다.

```cpp
ah2::set_log_directory("/var/log/my_robot");   // 이 폴더에 실행마다 파일을 만듭니다
ah2::set_log_to_file(false);                   // log 파일을 쓰지 않습니다
```

기본 폴더가 아닌 곳을 쓰려면 배포 과정에서 폴더를 미리 만들고 쓰기 권한을 부여하십시오. 폴더가 없으면 SDK가
만들지만, 상위 폴더에 쓰기 권한이 있어야 합니다.

```bash
sudo install -d -o robot -g robot -m 0750 /var/log/my_robot
```

SDK는 매 cycle 기록하지 않고 상태 전이와 사건이 있을 때만 남기므로, 파일이 커지는 속도는 운전 시간이 아니라
사건 빈도가 결정합니다. 오래 보관해야 하는 파일은 폴더 크기 한도에 걸리기 전에 밖으로 옮기십시오.

> [!WARNING]
> 폴더에 쓸 수 없으면 예외가 아니라 `log file off, cannot write in <folder> (<reason>)` warning 한 줄을 남기고
> 파일 기록을 멈춥니다. console까지 꺼 두고 callback도 등록하지 않았다면 아무 신호도 남지 않습니다. 프로그램을
> 실행한 뒤 파일이 생겼는지, 커지고 있는지 확인하십시오.

## 3. Callback sink

callback sink는 애플리케이션이 등록한 함수(callback)로 log를 넘기는 sink입니다. SDK log를 애플리케이션 logger나
ROS 2 logging에 함께 남길 때 사용합니다. callback은 log 한 줄을
[`LogRecord`](07_cpp_api_reference/logging.md#logrecord)로 받습니다.

```cpp
ah2::set_log_callback([](const ah2::LogRecord& record) {
  app_logger.write(map_level(record.level), record.logger, record.code, record.message);
});
```

| `LogRecord` 필드 | 내용 |
|---|---|
| `level` | 이 줄의 level |
| `time` | 일이 일어난 시각. 제어·통신 루프가 알린 사건은 그 사건이 일어난 cycle의 시각 |
| `logger` | `aidin_hand2.left`나 `aidin_hand2.right`. 한 로봇 핸드에 속하지 않는 줄은 `aidin_hand2` |
| `code` | 오류 번호. 번호가 없는 줄은 `0` |
| `message` | 본문. console과 log 파일이 앞에 붙이는 `[left] [E404] `는 들어 있지 않음 |

| 항목 | 값 |
|---|---|
| Level | `Debug` 이상 전부 |
| Count | 1개. 다시 호출하면 교체, `nullptr`이면 해제 |
| Other sinks | console·file sink와 무관 |

callback은 log를 남긴 스레드에서 동기적으로 호출됩니다. SDK 함수를 호출한 애플리케이션의 스레드나 SDK의 log
스레드입니다. 제어·통신 루프의 스레드에서 불리는 것은 루프가 내부 오류(E602)로 끝날 때 한 번뿐입니다. 다음을
지키십시오.

- 오래 걸리는 일(block I/O, 잠금 대기)을 하지 않습니다. 아래처럼 queue에 넣고 즉시 반환하십시오.
- callback 안에서 SDK 함수를 호출하지 않습니다. 그 함수가 남기는 log가 같은 callback을 다시 부릅니다.
- callback이 던진 예외는 SDK가 버리므로 log가 사라집니다. 예외를 밖으로 던지지 마십시오.

```cpp
ah2::set_log_to_console(false);
ah2::set_log_callback([&queue](const ah2::LogRecord& record) noexcept {
  queue.try_push(record);
});
```

callback이 늦게 반환하면 제어·통신 루프의 사건이 log로 옮겨지기 전에 쌓입니다. 쌓인 양이 한도를 넘으면 SDK는
일부 사건을 log에 남기지 못하고 `<count> realtime events dropped (event ring full)` warning을 남깁니다. 제어·통신
루프 자체는 늦어지지 않습니다.

## 4. 설정 시점

sink는 [`create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate)보다 먼저 결정하십시오.
그러지 않으면 `create()`가 남기는 warning(`disabled_actuators` 필드의 범위 밖 인덱스)이 원하는 곳에 남지 않습니다.

다음은 세 sink를 모두 정한 뒤 hand를 만드는 순서입니다.

```cpp
ah2::set_log_level(ah2::LogLevel::Info);
ah2::set_log_directory("/var/log/my_robot");
ah2::set_log_callback(callback);

ah2::Hand hand = manager.create(config);
hand.connect();
```

설정 함수는 언제든 호출할 수 있고 다음 줄부터 적용됩니다. 실행 중에 `set_log_directory()`를 호출하면 그 폴더에
새 파일을 만들어 이어 씁니다.

## 5. Log 기록

log 한 줄은 다음 조각으로 이루어집니다.

```text
[1764748800.123456789] [aidin_hand2] [info]     [left] homing complete, home position established
[1764748800.223456789] [aidin_hand2] [critical] [left] [E403] communication lost (no position, velocity, current, status_word)
```

| 부분 | 설명 |
|---|---|
| `[epoch.nanosecond]` | 일이 일어난 시각(wall clock) |
| `[aidin_hand2]` | logger 이름 |
| `[info]` | level. console sink는 10칸으로 맞추고 색을 입힘 |
| `[left]` | 로봇 핸드 좌우 구분. 한 로봇 핸드에 속한 줄에만 붙음 |
| `[E404]` | 오류 번호. [오류 메시지](13_error_messages.md)에 원인과 조치가 있는 줄에만 붙음 |
| message | 본문 |

제어·통신 루프가 알린 사건의 시각은 그 사건이 일어난 cycle의 시각입니다. 사건은 SDK의 log 스레드가 2 ms마다
모아서 쓰므로, 파일에서 줄의 순서와 시각의 순서가 조금 어긋날 수 있습니다.

[`connect()`](07_cpp_api_reference/hand.md#handconnect)가 성공하면 info level로 여러 줄짜리 Connection
Info를 남깁니다. 이 실행에 쓴 설정과 제어·통신 루프가 받은 실행 환경을 한 곳에서 확인할 수 있습니다.
아래 예에는 message 부분만 실었습니다.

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

| 행 | 설명 |
|---|---|
| `side`·`model`·`interface` | `HandConfig`의 `hand_side`·`hand_model`·`interface_name` 필드 |
| `rate` | 제어·통신 루프의 주기. 500 Hz로 고정 |
| `mode` | `connection_mode` 필드 |
| `safety` | `hand_safety_policy`·`tactile_safety_policy` 필드 |
| `auto_home` | `auto_home` 필드 |
| `scheduler` | 제어·통신 루프의 `SCHED_FIFO` 우선순위. 권한이 없으면 `SCHED_OTHER` |
| `cpu` | 제어·통신 루프가 실행 중인 CPU |
| `affinity` | `rt_cpu_affinity` 필드. `-1`이면 `none` |
| `memory` | 제어·통신 루프의 메모리를 잠갔으면 `locked`, 못 했으면 `not locked` |
| `actuators` | 전체 actuator 수 |
| `disabled` | `disabled_actuators` 필드로 끈 actuator 수 |
| `errors` | 연결 시점에 오류를 보고한 actuator 수 |
| `sdk` | SDK 버전 |

SDK log에는 호출과 상관없이 생긴 사건도 남습니다. actuator 오류, 빠진 프레임, 느려진 제어·통신 루프는 warning
level이고, 오류 번호가 있는 사건은 번호를 붙여 남깁니다.

로봇 핸드가 `Faulted` 상태가 되면 critical 줄 하나에 원인과 그 순간의 Diagnostics 표가 함께 남습니다. 다음은 이번
운전에서 3번째 actuator 오류가 생겨 `Faulted`가 된 기록의 message 부분입니다.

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

| 행 | 설명 |
|---|---|
| `alert`·`lifecycle`·`homing`·`rejected` | `Diagnostics`의 `alert`·`lifecycle`·`homing_state`·`rejected_command_count` 필드 |
| `counted` | 이번 운전에서 센 actuator 오류. actuator 번호와 오류 순서. 센 오류가 없으면 이 행이 없음 |
| `loop` | `loop_health` 필드 |
| actuator 표 | actuator마다 `enabled`·`issue`·오류 코드. `disabled_actuators` 필드에 넣은 actuator는 `disabled` |
| frame 표 | 프레임마다 `link_health` 값(ms). `0`은 한 번도 오지 않음, `-1`은 끊김 |

CAN 설정·통신·actuator처럼 애플리케이션 코드 밖에 원인이 있는 실패(E3xx 이상)는, 로봇 핸드가 `Faulted` 상태가 되지
않았으면 예외와 같은 문구 아래에 실패한 순간의 Diagnostics 표가 debug level로 남습니다. 인자나 호출 순서가 틀린
실패(E1xx·E2xx)는 남지 않습니다.

- 로봇 핸드의 프레임을 하나도 받지 못한 실패는 문구만 남습니다.
- 이 기록은 console의 기본 level(`Info`)에서는 보이지 않고 log 파일과 callback에만 전달됩니다.

함수가 던진 예외는 console의 기본 level에서 보이지 않으므로, 애플리케이션 쪽 log에 `what()`을 한 번
남기십시오. [`Exception::what()`](07_cpp_api_reference/types_error.md#exception--stdruntime_error)에도 `[E403]` 같은
오류 번호가 들어 있어서, SDK log와 같은 번호로 맞춰 볼 수 있습니다.

```cpp
try {
  // SDK 호출
} catch (const ah2::Exception& error) {
  app_logger.error("SDK {}", error.what());
}
```

번호별 원인과 조치는 [오류 메시지](13_error_messages.md)에 있습니다. 사고 원인을 추적하기 위해
무엇을 함께 남겨야 하는지는 [C++ 사용 가이드](06_cpp_usage_guide.md#83-diagnostics-기록)에 정리돼 있습니다.

> [!IMPORTANT]
> 안전 판단은 log에 의존하지 말고 [`Diagnostics`](06_cpp_usage_guide.md#8-diagnostics)의 `alert`·`lifecycle`
> 필드와 [actuator 오류](06_cpp_usage_guide.md#81-actuator-오류)를 직접 확인하십시오. SDK 밖에 둔 안전 회로도
> 마찬가지입니다.

## 6. 종료

종료는 로봇 핸드를 먼저 정지시키고 log를 flush하는 순서입니다.

```cpp
manager.destroy_all();   // Running인 hand는 quick stop을 확인하고 연결을 끊습니다
ah2::flush_log();
```

[`flush_log()`](07_cpp_api_reference/logging.md#flush_log)는 로봇 핸드를 정지시키는 함수가
아닙니다. 순서를 바꾸지 마십시오. 파기하지 않고 프로그램이 끝나는 경우의 동작은
[6.9.5 프로그램이 끝날 때](06_cpp_usage_guide.md#95-프로그램이-끝날-때)에 있습니다.

## 7. 전체 예제

다음은 세 sink를 모두 설정하고 예외까지 남긴 뒤 순서대로 종료하는 예입니다. logging 설정을
[`create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate)보다 앞에 두고,
[`flush_log()`](07_cpp_api_reference/logging.md#flush_log)를 로봇 핸드 종료 뒤에 두는 순서를
그대로 담았습니다.

```cpp
#include <iostream>
#include <string>
#include <aidin_hand2/aidin_hand2.hpp>

namespace ah2 = aidin_hand2;

// ------------------------------ Application ---------------------------------
// 여기서는 표준 출력에 그대로 찍습니다. application logger로 넘기려면
// level을 그 logger의 level로 변환해 전달하십시오

void app_log(ah2::LogLevel level, const std::string& logger, const std::string& message)
{
  std::cout << "[app] [" << static_cast<int>(level) << "] [" << logger << "] " << message << '\n';
}

// -------------------------------- Logging -----------------------------------

int main()
{
  // sink는 create()보다 먼저 결정합니다
  ah2::set_log_level(ah2::LogLevel::Info);                   // console sink에만 적용
  ah2::set_log_directory("/var/log/my_robot");               // Debug 이상 전부, 실행마다 파일 하나
  ah2::set_log_callback([](const ah2::LogRecord& record) noexcept {
    app_log(record.level, record.logger, record.message);    // 즉시 반환합니다
  });

  ah2::HandManager manager;
  int exit_code = 0;

  try {
    ah2::HandConfig config{"can0", ah2::HandSide::Right, ah2::HandModel::Gen2};
    ah2::Hand hand = manager.create(config);
    hand.connect();
    hand.run();

    // 제어 코드

  } catch (const ah2::Exception& error) {
    // 오류 번호가 붙은 what()을 애플리케이션 log에 남깁니다
    app_log(ah2::LogLevel::Error, "app", error.what());
    exit_code = 1;
  }

  manager.destroy_all();   // 로봇 핸드를 정지시키고 연결을 끊습니다
  ah2::flush_log();        // 남은 log를 내보냅니다
  return exit_code;
}
```

`manager`를 `try` 밖에 선언한 이유는 예외로 빠져나온 경로에서도 종료 순서를 지키기 위해서입니다.
`manager`의 소멸자에 맡기면 `flush_log()`가 로봇 핸드 종료보다 먼저 실행됩니다.
