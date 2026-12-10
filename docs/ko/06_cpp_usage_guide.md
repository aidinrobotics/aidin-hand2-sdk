[← AIDIN Hand Gen2 SDK](../../README.ko.md) | [English](../en/06_cpp_usage_guide.md) | 한국어

# C++ 사용 가이드

AIDIN Hand Gen2는 finger 5개의 joint 21개(active 16 + passive 5)를 actuator 16개로 움직이는 로봇
핸드이고, 손끝, 손마디, 손바닥에 촉각 센서가 있습니다. 이 문서는 SDK를 애플리케이션에 연결해
제어하는 방법을 설명합니다. 먼저 [5. 빌드와 설치](05_sdk_build_and_install.md)를 마치십시오.

모든 심볼은 `aidin_hand2` namespace에 있고, 이 문서의 코드는 `ah2`를 alias로 사용합니다. 심볼과 필드 목록은
[7. C++ API 레퍼런스](07_cpp_api_reference.md)에 있습니다.

예제는 [`cpp/examples/`](../../cpp/examples)에 있고 SDK를 빌드할 때 함께 만들어지므로, `cpp/build/` 아래의
같은 이름의 실행 파일을 실행합니다. 인자 3개의 기본값은 `right`·`can0`·`gen2`입니다.

```bash
./cpp/build/04_homing left can0 gen2b      # [right|left] [interface] [gen2|gen2b]
```

모든 예제는 결과를 터미널에 출력합니다. `Ctrl-C`·`Ctrl-Z`를 받으면 반복 중단 → stop 확인 → 연결 끊음 →
종료 순으로 끝납니다. 예제마다 첫 주석에 확인 대상과 AIDIN Hand Gen2가 실제로 움직이는지를 적었으므로 실행
전에 읽으십시오.

## 목차

&nbsp;&nbsp;[**1. HandManager와 Hand**](#1-handmanager와-hand)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[1.1 타입](#11-타입)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[1.2 HandConfig](#12-handconfig)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[1.3 생성과 소멸](#13-생성과-소멸)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[1.4 HandDescription](#14-handdescription)<br>
&nbsp;&nbsp;[**2. Lifecycle**](#2-lifecycle)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[2.1 Lifecycle 상태](#21-lifecycle-상태)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[2.2 상태 전이 호출](#22-상태-전이-호출)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[2.3 전이 실패](#23-전이-실패)<br>
&nbsp;&nbsp;[**3. Homing**](#3-homing)<br>
&nbsp;&nbsp;[**4. 제어 설정**](#4-제어-설정)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[4.1 Max effort](#41-max-effort)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[4.2 Controller](#42-controller)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[4.2.1 Joint position controller](#421-joint-position-controller)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[4.2.2 Joint impedance controller](#422-joint-impedance-controller)<br>
&nbsp;&nbsp;[**5. 명령**](#5-명령)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.1 명령 타입](#51-명령-타입)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.2 검사와 clamp](#52-검사와-clamp)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.2.1 상태에 따른 거부](#521-상태에-따른-거부)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.2.2 값에 따른 거부](#522-값에-따른-거부)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.2.3 동작 범위 clamp](#523-동작-범위-clamp)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.3 명령 유지](#53-명령-유지)<br>
&nbsp;&nbsp;[**6. Kinematics**](#6-kinematics)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[6.1 변환 함수](#61-변환-함수)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[6.2 Active joint와 passive joint](#62-active-joint와-passive-joint)<br>
&nbsp;&nbsp;[**7. HandState**](#7-handstate)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[7.1 Actuator와 joint](#71-actuator와-joint)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[7.2 TactileState](#72-tactilestate)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[7.3 CommandedState](#73-commandedstate)<br>
&nbsp;&nbsp;[**8. Diagnostics**](#8-diagnostics)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.1 Actuator 오류](#81-actuator-오류)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.2 통신 끊김](#82-통신-끊김)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.3 Diagnostics 기록](#83-diagnostics-기록)<br>
&nbsp;&nbsp;[**9. 오류 처리**](#9-오류-처리)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.1 예외와 거부](#91-예외와-거부)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.2 실패 감지](#92-실패-감지)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.3 복구 패턴](#93-복구-패턴)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.3.1 직접 관리하는 lifecycle](#931-직접-관리하는-lifecycle)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.3.2 외부에서 관리하는 lifecycle](#932-외부에서-관리하는-lifecycle)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.3.3 실패 시 종료](#933-실패-시-종료)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.4 Faulted에서 복구](#94-faulted에서-복구)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.5 프로그램이 끝날 때](#95-프로그램이-끝날-때)

## 1. HandManager와 Hand

### 1.1 타입

SDK는 [`HandManager`](07_cpp_api_reference/hand_manager.md#handmanager)와
[`Hand`](07_cpp_api_reference/hand.md#hand)를 통해 AIDIN Hand Gen2에 접근합니다. `HandCore`는 로봇 핸드의 연결, 상태,
제어를 담당하는 SDK 내부 객체이며, 사용자는 `Hand`를 통해서만 `HandCore`에 접근합니다.

- `HandManager`: `HandCore`를 생성하고 파기하는 factory. `Hand`를 반환합니다
- `Hand`: `HandCore` 하나를 가리키는 handle. 연결·제어·설정·조회를 수행합니다

### 1.2 HandConfig

[`HandConfig`](07_cpp_api_reference/types_config.md#handconfig)는 `Hand`의 동작을 설정합니다.
`interface_name`·`hand_side`·`hand_model` 필드는 생성자에서 받고, 나머지 필드는 기본값이 있습니다.

```cpp
// 예시 값입니다. 기본값은 아래 표에 있습니다
ah2::HandConfig config{"can0", ah2::HandSide::Left, ah2::HandModel::Gen2};  // 생성자 인자 3개는 필수
config.auto_home              = false;
config.rt_cpu_affinity        = -1;
config.disabled_actuators     = {};                                   // 예: {3, 7}
config.connection_mode        = ah2::ConnectionMode::TactileIncluded;
config.actuator_safety_policy = ah2::SafetyPolicy::Safe;
config.tactile_safety_policy  = ah2::SafetyPolicy::Safe;
```

| 필드 | 기본값 | 설명 |
|---|---|---|
| `interface_name` | 필수 | CAN interface 이름 |
| `hand_side` | 필수 | 로봇 핸드 좌우 구분 (왼손/오른손) |
| `hand_model` | 필수 | 로봇 핸드 모델 (`Gen2`/`Gen2B`) |
| `auto_home` | `true` | [`run()`](07_cpp_api_reference/hand.md#handrun)이 homing까지 함. `homing_state` 값이 `Succeeded`이면 생략 |
| `rt_cpu_affinity` | `-1` | 제어·통신 루프 스레드를 고정할 CPU. `-1`은 고정 안 함 |
| `disabled_actuators` | `{}` | 사용하지 않을 [actuator 인덱스](07_cpp_api_reference/types_description.md#actuator-인덱스) |
| `connection_mode` | `TactileIncluded` | SDK가 사용하는 CAN 프레임 |
| `actuator_safety_policy` | `Safe` | actuator 오류에 적용하는 안전 정책 |
| `tactile_safety_policy` | `Safe` | tactile 프레임 끊김에 적용하는 안전 정책 |

`disabled_actuators` 필드는 전원을 인가하지 않을 actuator를 지정합니다. 물리적으로 없는 actuator 또는
고장으로 당장 사용하지 않을 actuator를 제외하고 구동할 때 사용합니다.
되도록 **finger 단위**로 지정하십시오.

`connection_mode` 필드의 값은 다음 기준으로
고릅니다([`ConnectionMode`](07_cpp_api_reference/types_config.md#enum-connectionmode)).

- `TactileIncluded`(기본값): tactile 센서가 있는 로봇 핸드
- `TactileExcluded`: tactile 센서가 없는 로봇 핸드이거나 tactile 값을 쓰지 않을 때
- `TactileOnly`: actuator 없이 tactile 값만 읽을 때. [`run()`](07_cpp_api_reference/hand.md#handrun)·
  [`home()`](07_cpp_api_reference/hand.md#handhome)은 거부됩니다

`actuator_safety_policy` 필드는 actuator 오류에, `tactile_safety_policy` 필드는 tactile 프레임 끊김에 적용할
안전 정책을 정합니다. 값별 결과는 다음과 같고, 경우별 동작은
[`SafetyPolicy`](07_cpp_api_reference/types_config.md#enum-safetypolicy)에 있습니다.

- `Safe`(기본값): `run()`·`home()`을 호출할 때 actuator 오류가 있거나 tactile 프레임이 끊겨 있으면 거부.
  `Running` 중 actuator 오류가 3번째로 발생하거나 100 ms 안에 해제되지 않으면 `Faulted`. `UnderVoltageError`는
  세지 않음
- `StrictSafe`: `Safe`와 같고 `UnderVoltageError`도 셈. `Running` 중 tactile 프레임이 끊기면 `Faulted`
- `LooseSafe`: actuator 오류가 있어도 계속 운전. tactile 프레임을 기다리지 않음

> [!WARNING]
> `actuator_safety_policy`가 `LooseSafe`이면 actuator 오류가 반복되어도 로봇 핸드가 멈추지 않습니다. 개발과 하드웨어
> 점검에만 사용하십시오. 연결할 때 warning log가 남습니다.

### 1.3 생성과 소멸

[`create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate)는 `HandCore`를 생성하고 그 `HandCore`를 가리키는
`Hand`를 반환합니다. CAN 연결은
[`connect()`](07_cpp_api_reference/hand.md#handconnect)가 수행합니다.

```cpp
void grip(ah2::Hand& hand);   // Hand는 이동만 할 수 있으므로 다른 함수에는 참조로 넘깁니다

ah2::HandManager manager;
ah2::Hand hand = manager.create(config);
```

- [`destroy()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy)·
  [`destroy_all()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy_all)·manager 소멸: `Running` 상태이면
  stop 확인 → 연결 끊음 → `Hand` 무효(이후 메서드 호출은 예외)
- 파기하지 않고 프로그램이 끝나는 경우는 [6.9.5 프로그램이 끝날 때](#95-프로그램이-끝날-때)에 있습니다.
- `Hand`의 메서드는 여러 스레드에서 호출할 수 있고, 상태 전이 함수는 한 번에 하나씩 실행됩니다.

`HandManager` 하나가 여러 `HandCore`를 소유할 수 있습니다. 로봇 핸드 2대는 `interface_name`과 `hand_side` 필드가 다른 설정으로 `create()`를 두 번 호출해 만듭니다. 다음은
모델이 다른 로봇 핸드 2대를 만드는 예입니다.

```cpp
ah2::HandConfig left_config{"can0", ah2::HandSide::Left, ah2::HandModel::Gen2};
ah2::HandConfig right_config{"can1", ah2::HandSide::Right, ah2::HandModel::Gen2B};
ah2::Hand left  = manager.create(left_config);
ah2::Hand right = manager.create(right_config);
```

### 1.4 HandDescription

상태·명령·설정·진단·kinematics의 배열은 모두 `std::vector`이고, 길이와 순서는 hand 모델마다
[`HandDescription`](07_cpp_api_reference/types_description.md#handdescription)이 정합니다. 배열 길이는 숫자 대신
`HandDescription`의 개수 필드로 정하십시오.

`HandDescription`은 `Hand`의 [`get_description()`](07_cpp_api_reference/hand.md#handget_description)으로
읽고, 명령과 상태는 다음과 같이 `HandDescription`으로 만듭니다.

```cpp
const ah2::HandDescription& description = hand.get_description();

ah2::JointPositionCommand command(description);   // target은 길이 active_joint_count, 모두 0
ah2::HandState state(description);                // 모든 배열이 그 모델의 길이
```

| 필드 | 정하는 것 | Gen2·Gen2B |
|---|---|---|
| `actuator_count` | actuator 명령, `ActuatorState`, max effort, `actuator_health`의 길이 | 16 |
| `joint_count` | `JointState`의 길이(passive joint 포함) | 21 |
| `active_joint_count` | joint 명령과 `stiffness`의 길이 | 16 |
| `taxel_count` | `TactileState`의 길이 | 143 |
| `actuator_names` · `joint_names` | actuator·joint 배열의 인덱스마다 이름 | `thumb_actuator0`, `thumb_joint0` 등 |
| `active_joints` | active joint마다 joint 인덱스 | `0, 1, 2, 3, 5, 6, 7, 9, …` |
| `tactile_areas` | hand 모델이 가진 tactile 영역과 순서 | `Thumb`~`Baby`, `Palm` |
| `frame_names` | `link_health`의 순서와 프레임 이름 | 12개 |

`Hand` 없이 `HandDescription`을 읽을 때는 free function [`get_description()`](07_cpp_api_reference/types_description.md#get_description)에
`HandModel`을 넘깁니다.

```cpp
const ah2::HandDescription& description = ah2::get_description(ah2::HandModel::Gen2B);
```

> [!TIP]
> 이 장의 내용은 다음 예제로 확인할 수 있습니다.
>
> - [`01_create_and_destroy.cpp`](../../cpp/examples/01_create_and_destroy.cpp): `destroy()` 호출 뒤 handle이
>   예외를 던지는 것을 확인합니다. 로봇 핸드 없이도 실행됩니다.
> - [`02_two_hands.cpp`](../../cpp/examples/02_two_hands.cpp): 로봇 핸드 2대의 cycle이 서로 무관하게
>   진행되는 것을 출력합니다.

## 2. Lifecycle

### 2.1 Lifecycle 상태

[`Hand`](07_cpp_api_reference/hand.md#hand)의 lifecycle은
[`HandLifecycle`](07_cpp_api_reference/types_state.md#enum-handlifecycle) enum에 정의된 다음 4개 상태 중
하나입니다. 현재 lifecycle은 [`get_lifecycle()`](07_cpp_api_reference/hand.md#handget_lifecycle)로 확인합니다.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/lifecycle/lifecycle_dark.svg">
  <img src="../assets/lifecycle/lifecycle.svg" alt="Hand lifecycle 상태 전이">
</picture>

| 상태 | 설명 |
|---|---|
| `Disconnected` | CAN socket이 열리지 않음. `create()` 직후, `disconnect()` 뒤 |
| `Connected` | 프레임을 받지만 아무것도 보내지 않음(토크 없음). `stop()` 뒤 |
| `Running` | actuator enable을 확인하고 제어 명령을 보냄 |
| `Faulted` | SDK가 오류로 통신과 제어를 멈춤([6.9.2 실패 감지](#92-실패-감지)). `clear_fault()`·`disconnect()`로만 나감 |

`get_lifecycle()`이 반환하는 값은 요청한 값이 아니라 관측한 값입니다. 예를 들어 `run()`이 enable을 확인하기
전에는 `Connected` 상태입니다.

### 2.2 상태 전이 호출

상태 전이 함수는 요청한 동작이 확인될 때까지 기다린 뒤 반환합니다.

| 메서드 | 호출 가능 상태 | 성공 후 상태 | 확인 기준 | 제한 시간 |
|---|---|---|---|---|
| [`connect()`](07_cpp_api_reference/hand.md#handconnect) | `Disconnected` | `Connected` | `connection_mode` 필드가 정한 프레임이 모두 도착 | 10 s |
| [`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect) | 모든 상태 | `Disconnected` | `Running`이었으면 actuator stop | 1000 ms |
| [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) | `Connected` · `Faulted` | `Connected` | (`Faulted`였으면 재연결) → actuator 오류 해제 | 10 s + 1 s |
| [`run()`](07_cpp_api_reference/hand.md#handrun) | `Connected` | `Running` | actuator enable | 4000 ms |
| [`stop()`](07_cpp_api_reference/hand.md#handstop) | `Running` | `Connected` | actuator stop | 1000 ms |
| [`home()`](07_cpp_api_reference/hand.md#handhome) | `Connected` · `Running` | `Running` | actuator enable과 homing 완료 | 단계별 |

- 호출 가능 상태가 아니면 E2xx 예외를 던집니다([13.3 E2xx 호출 순서](13_error_messages.md#3-e2xx-호출-순서)).
  `Faulted` 상태에서는 `Faulted` 상태로 만든 원인의 번호로 던집니다([13.1.3 Faulted에서 거부된 호출](13_error_messages.md#13-faulted에서-거부된-호출)).
- 이미 성공 후 상태이면 아무것도 하지 않고 성공합니다.

> [!NOTE]
> 설정 함수([`set_max_effort()`](07_cpp_api_reference/hand.md#handset_max_effort)·
> [`set_controller_config()`](07_cpp_api_reference/hand.md#handset_controller_config))와 `get_`으로 시작하는 조회
> 함수는 `Faulted` 상태를 포함한 모든 lifecycle 상태에서 호출할 수 있습니다.

### 2.3 전이 실패

`run()`은 `disabled_actuators` 필드에 지정한 actuator와 오류를 보고한 actuator를 뺀 나머지 actuator가 모두 enable되면
성공합니다.

상태 전이 함수는 제한 시간 안에 확인하지 못하면 예외를 던집니다. 기다리는 동안 `Faulted` 상태가 되면 제한 시간을
기다리지 않고 바로 예외를 던집니다. 실패한 뒤의 lifecycle은 다음과 같습니다.

- `connect()` 실패: `Disconnected`
- `run()`·`home()` 실패: 명령 `Idle` → stop 확인 → `Connected`
- `stop()` 실패, 또는 `run()`·`home()`이 stop까지 확인하지 못함: `Faulted`

같은 함수를 다시 호출하면 직전 호출을 이어 가지 않고, **다시 호출한 시점의 lifecycle과 actuator 상태로 처음부터
확인합니다.**

> [!TIP]
> 이 장의 내용은 다음 예제로 확인할 수 있습니다.
>
> - [`03_lifecycle_walkthrough.cpp`](../../cpp/examples/03_lifecycle_walkthrough.cpp): 숫자 키로
>   전이 함수를 선택해 호출합니다. 어느 lifecycle에서든 모든 함수를 호출할 수 있어 거부되는 경우도
>   확인할 수 있고, 상태 줄이 계속 갱신되므로 CAN cable을 분리하면 `Faulted`로 전이하는 과정이
>   나타납니다.

## 3. Homing

homing은 각 finger를 hard stop까지 밀어 원점을 정하는 절차입니다.
[`homing_state`](07_cpp_api_reference/types_state.md#enum-homingstate) 필드가 `Succeeded`가 되기 전에는
[`set_command()`](07_cpp_api_reference/hand.md#handset_command)가
[`Idle`](07_cpp_api_reference/types_command.md#idle)이 아닌 명령을 거부하고 `false`를 반환합니다. SDK log에는
`[E205] cannot set command: not homed` 줄이 남습니다.

> [!WARNING]
> finger가 완전히 펴지지 못하게 막혀 있으면 SDK가 막힌 지점을 hard stop으로 인식해, 원점이
> 어긋난 채 `homing_state` 값이 `Succeeded`가 됩니다. homing 전에 주변을 비우고 완료까지 접촉하지 마십시오.

[`home()`](07_cpp_api_reference/hand.md#handhome)은 완료까지 대기하고, 실패하면 예외를 던집니다. 다음은 예외를
처리하는 예입니다.

```cpp
try {
  hand.home();
} catch (const ah2::Exception& error) {
  // E504이면 메시지의 단계와 actuator 번호를 확인합니다
}
```

- `Connected` 상태에서 호출하면 homing이 actuator를 enable하고 `Running` 상태가 되므로
  [`run()`](07_cpp_api_reference/hand.md#handrun)을 먼저 호출할 필요가 없습니다.
- `auto_home` 필드가 `true`(기본값)이면 `run()`이 homing까지 합니다. `homing_state` 값이 `Succeeded`가 아니면
  `Running` 상태에서 호출한 `run()`도 homing을 시작합니다.
- 성공: `homing_state` 값이 `Succeeded`가 되고 log에 `homing complete`가 남습니다. 모든 actuator가 encoder count
  `1000`을 유지합니다.
- 실패: `homing_state` 값이 `Failed`가 되고 예외를 던집니다([13.6 E5xx Actuator](13_error_messages.md#6-e5xx-actuator)).
- `home()`이 기다리는 동안에도 다른 스레드에서 `set_command()`를 호출할 수 있습니다. homing이 끝나기 전에 보낸
  `Idle`이 아닌 명령은 거부되고, homing이 끝난 뒤에도 보내지지 않습니다.
- [`connect()`](07_cpp_api_reference/hand.md#handconnect)와 `Faulted` 상태에서의
  [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) 뒤에는 `homing_state` 값이 `NotRun`이므로 homing을
  다시 합니다.

> [!TIP]
> 이 장의 내용은 다음 예제로 확인할 수 있습니다.
>
> - [`04_homing.cpp`](../../cpp/examples/04_homing.cpp): homing 전에 보낸 joint 명령이 거부되어
>   `set_command()`가 `false`를 반환하는 것을 확인하고, homing 뒤에 같은 명령을 받아들이는 것을
>   확인합니다. encoder count를 homing 전후로 함께 출력합니다.

## 4. 제어 설정

max effort와 controller 설정은 lifecycle과 관계없이 호출할 수 있고,
[`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect)·
[`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) 뒤에도 유지됩니다.

### 4.1 Max effort

max effort는 actuator effort의 상한입니다. 단위는 정격 전류(400 mA)의 0.1%, 기본값은 `1000`(400 mA)이고,
`[0, 2000]` 밖의 값은 그 범위로 제한해 적용합니다.

상한은 [`set_max_effort()`](07_cpp_api_reference/hand.md#handset_max_effort)로 설정합니다. actuator
전체에 같은 값을 적용하려면 `double` 하나를 전달합니다.

```cpp
hand.set_max_effort(1000.0);
```

actuator마다 다르게 적용하려면 길이가 `actuator_count`인 `std::vector<double>`을 전달합니다. 다음은 thumb
actuator에 `1000`, 나머지 actuator에 `800`을 적용하는 예입니다.

```cpp
const ah2::HandDescription& description = hand.get_description();

std::vector<double> max_effort(description.actuator_count, 800.0);
for (std::size_t a = 0; a < description.actuator_count; ++a) {
  if (description.actuator_finger[a] == ah2::Finger::Thumb) max_effort[a] = 1000.0;
}
hand.set_max_effort(max_effort);
```

`set_max_effort()`는 값에 NaN이나 Inf가 있거나 vector의 길이가 `actuator_count`와 다르면 상한을 바꾸지 않고
`false`를 반환합니다. 적용 중인 값은 [`get_max_effort()`](07_cpp_api_reference/hand.md#handget_max_effort)로 확인합니다.

### 4.2 Controller

controller 설정은 [`JointPositionConfig`](07_cpp_api_reference/types_config.md#jointpositionconfig)나
[`JointImpedanceConfig`](07_cpp_api_reference/types_config.md#jointimpedanceconfig)를
[`set_controller_config()`](07_cpp_api_reference/hand.md#handset_controller_config)에 넘겨 바꿉니다. 바꾼 설정은 다음
cycle부터 적용됩니다. 다음 경우에는 `set_controller_config()`가 기존 설정을 유지하고 `false`를 반환합니다.

- `cutoff_freq`·`deadband` 필드 값이 non-finite이거나 음수
- `stiffness` 필드에 non-finite이거나 0~1 밖의 값이 있거나, 길이가 `active_joint_count`와 다름

#### 4.2.1 Joint position controller

joint position controller는 joint 각도 명령을 actuator position으로 변환합니다. 입력에는 deadband와
low-pass filter가 적용되어 잡음과 불연속한 변화를 거릅니다. 다음은 기본값을 그대로 넣는 예입니다.

```cpp
ah2::JointPositionConfig position;
position.filter_enabled = true;
position.cutoff_freq    = 10.0;      // Hz
position.deadband       = 0.000873;  // rad
hand.set_controller_config(position);
```

| 필드 | 타입 | 기본값 | 설명 |
|---|---|---|---|
| `filter_enabled` | `bool` | `true` | filter 사용 여부. `false`면 deadband와 low-pass filter를 모두 생략 |
| `cutoff_freq` | `double` | `10.0` | 차단 주파수 [Hz]. `0`이면 생략 |
| `deadband` | `double` | `0.000873` | 무시할 변화의 크기 [rad]. `0`이면 생략 |

적용 중인 값은 [`get_joint_position_config()`](07_cpp_api_reference/hand.md#handget_joint_position_config)로 확인합니다.

#### 4.2.2 Joint impedance controller

joint impedance controller는 명령 각도와 측정 각도의 차이에 비례하는 actuator effort를 보냅니다. finger가
외력에 밀리게 두거나 쥐는 힘을 조절할 때 사용합니다. `stiffness` 필드는 active joint마다 0~1입니다.

`JointImpedanceConfig`는 [`HandDescription`](07_cpp_api_reference/types_description.md#handdescription)으로
만들고, `stiffness` 필드는 active joint 순서입니다. joint 이름으로 항목을 고를 때는 `active_joints` 필드로
joint 인덱스를 얻은 뒤 `joint_names` 필드에서 이름을 찾습니다.

다음은 index finger의 j2를 `0.5`로, 나머지 joint를 기본값 `0.8`로 설정하는 예입니다.

```cpp
const ah2::HandDescription& description = hand.get_description();

ah2::JointImpedanceConfig impedance(description);   // 모든 active joint가 0.8
for (std::size_t j = 0; j < description.active_joint_count; ++j) {
  const std::string& name = description.joint_names[description.active_joints[j]];
  if (name == "index_joint2") impedance.stiffness[j] = 0.5;
}
hand.set_controller_config(impedance);
```

| 필드 | 타입 | 기본값 | 설명 |
|---|---|---|---|
| `stiffness` | `std::vector<double>` | 모두 `0.8` | active joint별 stiffness, 0~1. 길이 `active_joint_count` |
| `filter_enabled` | `bool` | `true` | 목표 low-pass filter 사용 여부 |
| `cutoff_freq` | `double` | `10.0` | low-pass filter의 차단 주파수 [Hz], 0 이상 |

적용 중인 값은 [`get_joint_impedance_config()`](07_cpp_api_reference/hand.md#handget_joint_impedance_config)로
확인합니다.

> [!TIP]
> 이 장의 내용은 다음 예제로 확인할 수 있습니다. controller마다 파일이 하나씩입니다.
>
> - [`05_max_effort.cpp`](../../cpp/examples/05_max_effort.cpp): 상한을 높이며 측정 전류가 함께 증가하는 것과
>   `[0, 2000]` 밖의 값이 거부되지 않고 그 범위로 제한되는 것을 출력합니다.
> - [`06_position_controller.cpp`](../../cpp/examples/06_position_controller.cpp): 같은 계단 입력에서 filter
>   설정마다 로봇 핸드로 보내는 값을 나란히 출력합니다.
> - [`07_impedance_controller.cpp`](../../cpp/examples/07_impedance_controller.cpp): index finger j2의
>   `stiffness` 값을 0.2·0.5·1로 높이며 로봇 핸드로 보내는 effort가 증가하는 것을 출력합니다.

## 5. 명령

### 5.1 명령 타입

명령은 5종류의 struct로 구분되며, [`set_command()`](07_cpp_api_reference/hand.md#handset_command)에
하나를 전달하여 전송합니다. 명령은 `Running` 상태이고 homing이 끝난 뒤 보내며, 보내면 finger가 움직입니다.
전송한 명령이 유지되는 기간은 [6.5.3 명령 유지](#53-명령-유지)에 있습니다.

| 명령 구조체 | 입력 | Actuator로 보내는 값 |
|---|---|---|
| [`JointPositionCommand`](07_cpp_api_reference/types_command.md#jointpositioncommand) | joint position [rad] | actuator position |
| [`JointImpedanceCommand`](07_cpp_api_reference/types_command.md#jointimpedancecommand) | joint position [rad] | actuator effort |
| [`ActuatorPositionCommand`](07_cpp_api_reference/types_command.md#actuatorpositioncommand) | actuator position [encoder count] | actuator position |
| [`ActuatorEffortCommand`](07_cpp_api_reference/types_command.md#actuatoreffortcommand) | actuator effort [정격 전류의 0.1%] | actuator effort |
| [`Idle`](07_cpp_api_reference/types_command.md#idle) | 없음 | actuator effort `0` |

`target` 필드가 있는 명령 4개는 [`HandDescription`](07_cpp_api_reference/types_description.md#handdescription)으로
만들고, 기본 생성자가 없습니다. 인덱스마다의 이름과 순서는
[1.2 Joint와 actuator](01_specification.md#2-joint와-actuator)에 있습니다.

다음 예의 `description`은 `hand.get_description()`의 결과입니다.

`JointPositionCommand`의 `target`은 rad 단위입니다.

```cpp
ah2::JointPositionCommand joint_position(description);
joint_position.target = {
    0.20,  0.35,  0.10, 0.25,   // thumb   j0 j1 j2 j3
    0.08,  0.45,  0.30,         // index   j1 j2 j3
    0.04,  0.55,  0.40,         // middle
   -0.04,  0.65,  0.50,         // ring
   -0.08,  0.75,  0.60};        // baby
hand.set_command(joint_position);
```

`JointImpedanceCommand`의 `target`도 rad 단위이고, 같은 `target`을 보내면 actuator position 대신 actuator
effort가 전송됩니다.

```cpp
ah2::JointImpedanceCommand joint_impedance(description);
joint_impedance.target = joint_position.target;
hand.set_command(joint_impedance);
```

`ActuatorPositionCommand`의 `target`은 encoder count 단위이고 controller를 거치지 않습니다. 다음 값은 위 `joint_position`
명령과 같은 자세를 Gen2의 encoder count로 나타낸 것입니다. SDK는 `1000`보다 작은 값을 `1000`으로 보냅니다.

```cpp
ah2::ActuatorPositionCommand actuator_position(description);
actuator_position.target = {
    26807, 85281, 104262, 26122,  // thumb   a0 a1 a2 a3
    53624, 46021, 17926,          // index   a1 a2 a3
    64675, 60874, 26471,          // middle
    74746, 78547, 36058,          // ring
    87557, 95153, 46702};         // baby
hand.set_command(actuator_position);
```

`ActuatorEffortCommand`의 `target`은 정격 전류의 0.1% 단위입니다. 다음은 모든 actuator에 `300`을 전송하는
예입니다.

```cpp
ah2::ActuatorEffortCommand actuator_effort(description);
actuator_effort.target.assign(description.actuator_count, 300.0);
hand.set_command(actuator_effort);
```

제어를 끝내려면 [`stop()`](07_cpp_api_reference/hand.md#handstop)을 호출합니다. `stop()`은 actuator의 stop을 확인할
때까지 기다리고, 다시 제어하려면 `run()`을 호출해야 합니다.

`Idle`은 제어 루프 안에서 `Running` 상태를 유지한 채 힘을 뺄 때 보내는 명령이며, 모든 actuator에 effort `0`을
보냅니다. `stop()`과 달리 `set_command()`는 바로 반환하고, 다음 명령을 보낼 때 `run()`을 다시 호출하지 않아도
됩니다.

```cpp
hand.set_command(ah2::Idle{});
```

동일한 인덱스의 joint와 actuator는 서로 대응하지 않습니다. joint 공간과 actuator 공간의 변환은
[6.6 Kinematics](#6-kinematics)에 있습니다.

### 5.2 검사와 clamp

`set_command()`는 길이 검사 → 상태 검사 → 값 검사 → 동작 범위 투영(joint 명령)을 차례로
수행한 뒤 명령을 받아들이고 `true`를 반환합니다. `true`는 SDK가 다음 cycle부터 그 명령을 사용한다는 뜻이며,
finger가 목표에 도달했다는 뜻은 아닙니다.

검사를 하나라도 통과하지 못하면 `set_command()`는 명령을 거부하고 `false`를 반환합니다. SDK는 거부한 명령을
보내지 않고 **직전 명령을 계속 보냅니다.** 거부 사유는 SDK log에 남습니다([6.9.1 예외와
거부](#91-예외와-거부)).

```cpp
if (!hand.set_command(joint_position)) {
  // 직전 명령이 계속 나갑니다. 거부 사유는 SDK log에 있습니다
}
```

#### 5.2.1 상태에 따른 거부

`set_command()`는 `lifecycle` 필드가 `Running`이고 `homing_state` 필드가 `Succeeded`일 때 명령을 받아들입니다.
`Idle`은 `Running` 상태이면 받아들입니다. 조건을 만족하지 않으면 명령을 거부합니다.

| 상태 | 번호 |
|---|---|
| `lifecycle`이 `Disconnected` | E202 |
| `lifecycle`이 `Connected`. `run()`이 enable을 확인하기 전 포함 | E204 |
| `lifecycle`이 `Running`이고 `homing_state`가 `Succeeded`가 아님 | E205. `Idle`은 받아들임 |
| `lifecycle`이 `Faulted` | `Faulted` 상태로 만든 사건의 번호([6.9.2 실패 감지](#92-실패-감지)) |

번호별 원인과 조치는 [13.3 E2xx 호출 순서](13_error_messages.md#3-e2xx-호출-순서)에 있습니다.

#### 5.2.2 값에 따른 거부

`target`에 NaN이나 Inf가 있거나 `ActuatorPositionCommand`의 `target`에 `int32` 범위 밖의 값이 있으면
`set_command()`는 명령을 거부합니다.
[`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics)의 `rejected_command_count` 필드가 1 늘고
warning log가 남습니다. `target`을 계산한 뒤 보내기 전에 finite인지 검사하십시오.

#### 5.2.3 동작 범위 clamp

값 검사를 통과한 joint 명령은 `target`이 finger별 동작 범위로 투영된 뒤 받아들여집니다. 범위 모델은
[12. Joint 동작 범위](12_workspace_limits.md)에 있습니다. 보내기 전에 투영 결과를 확인하려면
[`clamp()`](07_cpp_api_reference/types_command.md#jointpositioncommandclamp)를 `command.clamp(description)`처럼
호출합니다.

> [!WARNING]
> SDK는 동작 범위 안의 명령이면 finger끼리 닿거나 물체에 닿는 자세도 그대로 보냅니다. 충돌·속도·힘 제한은
> 애플리케이션에서 거십시오.

### 5.3 명령 유지

- 명령은 `set_command()`가 다음 명령을 받아들일 때까지 유지됩니다. 거부된 명령은 직전 명령을 바꾸지 않습니다.
- `Running` 상태를 벗어나면 명령이 `Idle`로 지워집니다. 다시 `Running` 상태가 되면 SDK는 아래 표의 명령부터
  적용하므로 필요한 명령을 다시 보내십시오.

| `Running`으로 들어가는 경로 | 처음 적용되는 명령 |
|---|---|
| [`run()`](07_cpp_api_reference/hand.md#handrun) | enable한 순간의 측정 위치를 유지하는 `ActuatorPositionCommand` |
| homing 성공 | 모든 actuator가 encoder count `1000`을 유지하는 `ActuatorPositionCommand` |

> [!TIP]
> 이 장의 내용은 다음 예제로 확인할 수 있습니다. 명령 종류마다 파일이 하나씩입니다.
>
> - [`08_idle.cpp`](../../cpp/examples/08_idle.cpp): `Connected` 상태에서 보낸 `Idle`이 거부되는 것,
>   `Idle`과 `stop()`의 측정 전류·속도 차이, `Running` 상태로 복귀할 때 시작하는 명령을 출력합니다.
> - [`09_joint_position.cpp`](../../cpp/examples/09_joint_position.cpp): 정상·범위 밖·NaN `target`을 차례로
>   보내, 범위 밖 `target`은 투영된 뒤 받아들여지고 NaN `target`은 거부되어 `false`가 반환되는 것을 확인합니다.
> - [`10_joint_impedance.cpp`](../../cpp/examples/10_joint_impedance.cpp): 같은 `target`을
>   `JointPositionCommand`·`JointImpedanceCommand`로 보내 `setpoint_mode`·`setpoint` 필드의 차이를 출력합니다.
> - [`11_actuator_position.cpp`](../../cpp/examples/11_actuator_position.cpp): `target`이 첫 cycle부터 그대로
>   보내지는 것과 `int32` 범위 검사를 확인합니다.
> - [`12_actuator_effort.cpp`](../../cpp/examples/12_actuator_effort.cpp): 부호에 따른 방향과, 상한보다 큰 값을
>   보낼 때 적용되는 값을 출력합니다.

## 6. Kinematics

kinematics 함수는 joint 공간과 actuator 공간을 변환하는 free function입니다. [`Hand`](07_cpp_api_reference/hand.md#hand) 없이도 호출할 수
있어, 명령을 전송하기 전에 target을 확인하거나 기록한 encoder 값을 나중에 joint 각도로 변환할
때 사용합니다.

### 6.1 변환 함수

변환 함수는 첫 인자로 `HandConfig`의 `hand_model` 필드와 같은 hand 모델을 받고, 입력과 출력의 길이는 그 모델의
[`HandDescription`](07_cpp_api_reference/types_description.md#handdescription)을 따릅니다.

| 함수 | 입력 | 출력 |
|---|---|---|
| [`fk_actuator_to_joint()`](07_cpp_api_reference/hand_kinematics.md#fk_actuator_to_joint) | encoder count, 길이 `actuator_count` | rad, 길이 `joint_count` |
| [`ik_joint_to_actuator()`](07_cpp_api_reference/hand_kinematics.md#ik_joint_to_actuator) | rad, 길이 `active_joint_count` | encoder count, 길이 `actuator_count` |

다음은 명령을 actuator position으로 바꾼 뒤 다시 joint 각도로 되돌리는 예입니다. 변환 함수는 결과를 마지막 인자에 씁니다.
출력 vector는 루프 밖에서 한 번 만들어 두고 호출마다 넘기십시오.

```cpp
std::vector<int>    encoder;   // 루프 밖에서 한 번 만듭니다
std::vector<double> joints;

// 매 cycle
ah2::ik_joint_to_actuator(config.hand_model, command.target, encoder);
ah2::fk_actuator_to_joint(config.hand_model, encoder, joints);
```

같은 encoder 값을 `fk_actuator_to_joint()`에 전달하면 `HandState` 구조체의 `joints.position_rad` 필드와 같은
결과를 얻습니다.

### 6.2 Active joint와 passive joint

active joint는 명령으로 각도를 지정하는 joint이고, passive joint는 지정 대상이 아닌 joint입니다.
`HandDescription`의 `active_joints` 필드는 active joint마다 joint 인덱스를 담습니다. 다음은 forward kinematics
결과에서 active joint를 골라 명령을 만드는 예입니다.

```cpp
const ah2::HandDescription& description = ah2::get_description(config.hand_model);
std::vector<double> joints;
ah2::fk_actuator_to_joint(config.hand_model, encoder, joints);

ah2::JointPositionCommand command(description);
for (std::size_t j = 0; j < description.active_joint_count; ++j) {
  command.target[j] = joints[description.active_joints[j]];
}
```

> [!IMPORTANT]
> forward kinematics 결과를 명령의 `target` 필드에 넣을 때는 위 예처럼 `active_joints` 필드로 고르십시오. 앞에서부터
> 길이 `active_joint_count`만큼 잘라 넣으면 thumb 뒤 finger부터 다른 joint에 값이 들어가 로봇 핸드가 의도와 다른
> 자세로 움직입니다.

> [!TIP]
> 이 장의 내용은 다음 예제로 확인할 수 있습니다.
>
> - [`13_kinematics.cpp`](../../cpp/examples/13_kinematics.cpp): target을 actuator로 변환한 뒤 다시
>   joint로 되돌려 왕복 오차를 출력합니다. 같은 비교를 forward kinematics 결과의 앞 16개 항목으로 수행한 결과도 함께 출력하므로
>   joint 인덱스와 active joint 인덱스의 차이가 수치로 나타납니다. 변환 부분은 로봇 핸드 없이도 실행됩니다.

## 7. HandState

[`HandState`](07_cpp_api_reference/types_state.md#handstate)는
[`get_state()`](07_cpp_api_reference/hand.md#handget_state)가 채우는 로봇 핸드의 값입니다. 루프 밖에서
[`HandDescription`](07_cpp_api_reference/types_description.md#handdescription)으로 한 번 만들고, 매 cycle
`get_state()`에 넘기십시오.

```cpp
ah2::HandState state(hand.get_description());   // 루프 밖에서 한 번 만듭니다

// 매 cycle
hand.get_state(state);
```

| 필드 | 설명 |
|---|---|
| `timestamp` | `get_state()`가 읽은 cycle의 시각 |
| `actuators` | actuator마다 위치·속도·전류 |
| `joints` | joint마다 각도·속도·추정 토크 |
| `tactile` | 촉각 센서 값 |
| `commanded` | 이번 cycle의 명령과 actuator에 보낸 값 |

`get_state()`와 [`get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics)가 채우는 값은 서로 다른
cycle의 값일 수 있습니다.

### 7.1 Actuator와 joint

`actuators` 필드([`ActuatorState`](07_cpp_api_reference/types_state.md#actuatorstate))는 actuator별 측정값이고,
`joints` 필드([`JointState`](07_cpp_api_reference/types_state.md#jointstate))는 actuator 값을 kinematics로 joint
공간에 옮긴 값입니다. 배열 순서와 joint 위치 그림은 [1.2 Joint와 actuator](01_specification.md#2-joint와-actuator)에
있습니다.

| 필드 | 단위 | 길이 |
|---|---|---|
| `actuators.position_count` | encoder count | `actuator_count` |
| `actuators.velocity_rpm` | rpm | `actuator_count` |
| `actuators.current_mA` | mA | `actuator_count` |
| `joints.position_rad` | rad | `joint_count` |
| `joints.velocity_rad_s` | rad/s | `joint_count` |
| `joints.effort_Nm` | N·m | `joint_count` |

`joints.effort_Nm` 필드는 actuator 전류로 추정한 값이라 실제 joint 토크와 다를 수 있고, passive joint인
joint4에서는 NaN입니다.

### 7.2 TactileState

`state.tactile` 필드([`TactileState`](07_cpp_api_reference/types_state.md#tactilestate))는 finger와 palm의
taxel마다 센서가 보낸 raw 값(`std::int32_t`, 단위 없음)입니다.

값은 영역별로 읽습니다. 영역은 [`TactileArea`](07_cpp_api_reference/types_description.md#enum-tactilearea) 값
(`Thumb`·`Index`·`Middle`·`Ring`·`Baby`·`Palm`)으로 고르고, hand 모델이 가진 영역은 `HandDescription`의
`tactile_areas` 필드에 있습니다. 다음은 `tactile_areas` 필드의 모든 영역을 영역 이름과 함께 출력하는 예입니다.

```cpp
const ah2::HandDescription& description = hand.get_description();
ah2::HandState state(description);
hand.get_state(state);

for (ah2::TactileArea area : description.tactile_areas) {
  std::printf("%-6s", ah2::to_string(area));
  for (std::int32_t value : state.tactile[area]) {
    std::printf(" %6d", value);
  }
  std::printf("\n");
}
```

taxel 하나는 영역과 영역 안의 인덱스로 읽습니다. finger 영역은
[`Finger`](07_cpp_api_reference/types_description.md#enum-finger) 값으로도 고를 수 있고, 같은 이름의 영역과 같은
값을 읽습니다.

```cpp
const std::int32_t value = state.tactile[ah2::TactileArea::Index][7];   // index finger의 7번 taxel
const std::int32_t same  = state.tactile[ah2::Finger::Index][7];        // 같은 taxel
```

taxel 번호 그림과 영역 안 인덱스의 대응은 [1.3 Tactile 센서](01_specification.md#3-tactile-센서)에 있습니다.

접촉을 판정하려면 아무것도 닿지 않은 상태에서
[`set_tactile_bias()`](07_cpp_api_reference/hand.md#handset_tactile_bias)를 호출하고, 다음 cycle부터
`state.tactile` 필드의 값(bias와의 차이)으로 판정하십시오.

```cpp
// 아무것도 로봇 핸드에 닿지 않은 상태에서 호출합니다
hand.set_tactile_bias();

// 다음 cycle부터 적용되므로 한 cycle 뒤에 읽습니다
std::this_thread::sleep_for(std::chrono::milliseconds(10));
ah2::HandState state(hand.get_description());
hand.get_state(state);                                    // tactile 필드는 bias와의 차이
const ah2::TactileState bias = hand.get_tactile_bias();   // 설정된 tactile bias
```

- 다음 cycle부터 `state.tactile` 필드는 taxel마다 raw 값에서 bias를 뺀 값이며, 음수일 수 있습니다.
- bias는 [`reset_tactile_bias()`](07_cpp_api_reference/hand.md#handreset_tactile_bias)를 호출할 때까지 유지되고
  `disconnect()`·`clear_fault()` 뒤에도 남습니다.
- `set_tactile_bias()`·`reset_tactile_bias()`는 `Connected`·`Running` 상태에서 요청을 받아들이고 `true`를
  반환합니다. 그 밖의 상태에서는 요청을 거부하고 `false`를 반환하며, 설정된 bias는 바뀌지 않습니다.

> [!NOTE]
> 온도와 오래 쥐고 있던 상태가 tactile raw 값을 바꾸므로, 접촉이 없을 때 `set_tactile_bias()`를 다시 호출하십시오.

### 7.3 CommandedState

`commanded` 필드([`CommandedState`](07_cpp_api_reference/types_state.md#commandedstate))는 이번 cycle에 적용 중인 명령과,
그 명령을 변환해 actuator에 보낸 값을 담습니다.

| 필드 | 타입 | 설명 |
|---|---|---|
| `commanded.command_mode` | [`CommandMode`](07_cpp_api_reference/types_command.md#enum-commandmode) | 이번 cycle에 적용 중인 명령의 종류 |
| `commanded.target` | `std::vector<double>` | 이번 cycle에 적용 중인 명령의 `target` |
| `commanded.setpoint_mode` | [`SetpointMode`](07_cpp_api_reference/types_state.md#enum-setpointmode) | `setpoint` 값의 종류 |
| `commanded.setpoint` | `std::vector<double>` | 명령을 변환해 actuator에 보낸 값. 길이 `actuator_count` |
| `commanded.source` | [`CommandSource`](07_cpp_api_reference/types_state.md#enum-commandsource) | 이번 cycle의 제어 주체 |

- `source` 필드가 `Command`이면 `set_command()`로 보낸 명령이 이번 cycle에 적용된 것입니다. 그 밖의 cycle에는
  `target`·`setpoint` 필드가 NaN입니다.
- `setpoint` 필드는 actuator에 보낸 값이고, 단위는 `setpoint_mode` 필드가 정합니다.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/command/command_flow_dark.svg">
  <img src="../assets/command/command_flow.svg" alt="명령 종류별로 거치는 controller와 actuator에 보내는 값">
</picture>

> [!TIP]
> 이 장의 내용은 다음 예제로 확인할 수 있습니다.
>
> - [`14_read_state.cpp`](../../cpp/examples/14_read_state.cpp): 필드를 차례로 출력하며 `run()`을
>   호출하기 전에 `setpoint_mode` 필드가 `None`인 것과 `get_state()`·`get_diagnostics()`가 값을 따로 읽는
>   것을 확인합니다.
> - [`15_tactile.cpp`](../../cpp/examples/15_tactile.cpp): 접촉이 없는 상태에서 `set_tactile_bias()`로
>   bias를 설정하고, 이후 bias와의 차이를 finger와 palm 영역별로 갱신해 출력합니다. 토크를 걸지 않습니다.

## 8. Diagnostics

[`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics)는 로봇 핸드와 제어·통신 루프의 상태를
한 구조체에 모은 것이며, [`get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics)가 채웁니다.
`HandState` 구조체와 같이 `Diagnostics` 구조체를 한 번 만들어 두고, 읽을 때마다 `get_diagnostics()`에
넘기십시오([6.7 HandState](#7-handstate)).

```cpp
ah2::Diagnostics diagnostics(hand.get_description());   // 루프 밖에서 한 번 만듭니다

// 매 cycle
hand.get_diagnostics(diagnostics);
```

`alert` 필드([`Alert`](07_cpp_api_reference/types_diagnostics.md#enum-alert))는 `alert` 필드를 뺀 나머지 필드를 SDK가 요약한
값입니다. `alert` 필드가 `None`이 아니면 아래 필드에서 원인을 찾습니다.

제어·통신 루프가 정상적으로 동작하는 동안 각 필드는 기대 값 열의 값을 가집니다. 값이 다르면 오른쪽 열의 절을
보십시오.

| 필드 | 기대 값 | 다를 때 볼 곳 |
|---|---|---|
| `alert` | `None` | 아래 행 |
| `lifecycle` | `Running` | `Faulted`이면 [6.9.4 Faulted에서 복구](#94-faulted에서-복구) |
| `homing_state` | `Succeeded` | [6.3 Homing](#3-homing) |
| `error_code` | `0` | `Faulted`로 만든 사건의 번호. [13. 오류 메시지와 조치](13_error_messages.md) |
| `actuator_health` | `issue`·오류 없음 | [6.8.1 Actuator 오류](#81-actuator-오류) |
| `link_health` | actuator 프레임 2 ms, tactile 프레임 10 ms 근처 | [6.8.2 통신 끊김](#82-통신-끊김) |
| `loop_health` | `period_ms` 2 ms 근처 | 아래 |
| `rejected_command_count` | 늘지 않음 | [6.5.2.2 값에 따른 거부](#522-값에-따른-거부) |

제어·통신 루프의 상태는 `loop_health` 필드([`LoopHealth`](07_cpp_api_reference/types_diagnostics.md#loophealth))로
확인합니다.

| 필드 | 설명 |
|---|---|
| `loop_health.cycles` | 제어·통신 루프 누적 cycle |
| `loop_health.deadline_misses` | 계산 시간이 목표 주기(2 ms)를 넘긴 cycle 누적 |
| `loop_health.period_ms` | 최근 1초 동안 cycle 시작 사이의 평균 간격 |
| `loop_health.compute_ms` | 마지막 cycle의 계산 시간 |

### 8.1 Actuator 오류

`actuator_health` 필드는 actuator마다 [`ActuatorHealth`](07_cpp_api_reference/types_diagnostics.md#actuatorhealth)를
담고, 길이는 `actuator_count`입니다.

| 필드 | 설명 |
|---|---|
| `enabled` | actuator가 Operation Enabled 상태인지. `Running`이 아니면 `false`가 정상 |
| `actuator_error_code` | actuator가 지금 보고하는 오류([`ActuatorErrorCode`](07_cpp_api_reference/types_diagnostics.md#enum-actuatorerrorcode)) |
| `issue` | SDK가 그 actuator에 대해 기록한 문제([`ActuatorIssue`](07_cpp_api_reference/types_diagnostics.md#enum-actuatorissue)) |

다음은 문제가 있는 actuator를 출력하는 예입니다.

```cpp
const ah2::HandDescription& description = hand.get_description();
ah2::Diagnostics diagnostics(description);
hand.get_diagnostics(diagnostics);

for (std::size_t i = 0; i < description.actuator_count; ++i) {
  const ah2::ActuatorHealth& actuator = diagnostics.actuator_health[i];
  if (actuator.issue != ah2::ActuatorIssue::None ||
      actuator.actuator_error_code != ah2::ActuatorErrorCode::None) {
    std::cerr << "actuator " << i << ": " << ah2::to_string(actuator.issue) << ", "
              << ah2::to_string(actuator.actuator_error_code) << '\n';
  }
}
```

오류를 보고한 actuator에 대한 SDK의 동작은 다음과 같습니다.

- 오류를 보고하거나 enable되지 않은 actuator는 명령 적용 대상에서 제외됩니다. SDK는 그 actuator에 위치는 측정
  위치를, effort는 `0`을 보냅니다.
- 언제 `Faulted` 상태가 되는지는 `actuator_safety_policy` 필드가 정합니다([6.1.2 HandConfig](#12-handconfig)).

값과 코드는 [13.9.1 Actuator 오류 코드](13_error_messages.md#91-actuator-오류-코드)에, `issue`가 기록되는 때는
[13.9.2 Actuator issue](13_error_messages.md#92-actuator-issue)에 있습니다.

### 8.2 통신 끊김

SDK는 프레임이 끊기면 다음과 같이 동작합니다.

- actuator 프레임이 100 ms 동안 오지 않으면 `Faulted` 상태가 되고, SDK가 아무것도 보내지 않으므로 actuator가
  마지막 명령을 유지할 수 있습니다.
- tactile 프레임이 끊기면 warning log가 남습니다. `tactile_safety_policy` 필드가 `StrictSafe`이고 `Running`
  상태이면 `Faulted` 상태가 됩니다.
- 통신이 복구되어도 `Faulted` 상태가 유지되므로
  [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault)를
  호출합니다([6.9.4 Faulted에서 복구](#94-faulted에서-복구)).
- 프레임별 수신 간격은 `link_health` 필드에 있습니다. 정상이면 actuator 프레임은 2 ms, tactile 프레임은 10 ms
  근처입니다.

### 8.3 Diagnostics 기록

SDK는 `Faulted` 상태가 된 순간과 E3xx 이상 실패의 `Diagnostics`를 log 파일에 표로
남깁니다([8.5 Log 기록](08_cpp_logging.md#5-log-기록)).

> [!TIP]
> 이 장의 내용은 다음 예제로 확인할 수 있습니다.
>
> - [`16_diagnostics.cpp`](../../cpp/examples/16_diagnostics.cpp): 진단 값만 읽어 출력하는
>   monitor입니다. `alert`와 `loop_health` 필드, actuator의 `issue`와 오류 코드를 갱신해 출력합니다.
>   토크를 걸지 않으므로 다른 프로그램과 함께 실행할 수 있습니다.

## 9. 오류 처리

SDK 호출이 요청한 동작을 끝내지 못하면 SDK는 예외를 던지거나 `false`를 반환합니다. 다음 그림은 애플리케이션의
호출과 로봇 핸드·CAN의 fault에서 시작된 오류가 예외·`lifecycle`·log로 애플리케이션까지 가는 길입니다.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/error_handling/error_handling_dark.svg">
  <img src="../assets/error_handling/error_handling.svg" alt="오류가 시작되는 두 곳에서 예외, lifecycle, log가 애플리케이션까지 가는 길">
</picture>

이름이 비슷한 3가지를 구별하십시오.

- 호출 실패: 예외나 `false` 반환으로 알림([6.9.1 예외와 거부](#91-예외와-거부))
- `Faulted`: `lifecycle` 값으로 확인([6.9.4 Faulted에서 복구](#94-faulted에서-복구))
- actuator 오류: `actuator_health` 필드로 확인([6.8.1 Actuator 오류](#81-actuator-오류))

### 9.1 예외와 거부

실패를 알리는 방법은 함수에 따라 2가지입니다.

- [`set_command()`](07_cpp_api_reference/hand.md#handset_command)·
  [`set_max_effort()`](07_cpp_api_reference/hand.md#handset_max_effort)·
  [`set_controller_config()`](07_cpp_api_reference/hand.md#handset_controller_config)·
  [`set_tactile_bias()`](07_cpp_api_reference/hand.md#handset_tactile_bias)·
  [`reset_tactile_bias()`](07_cpp_api_reference/hand.md#handreset_tactile_bias): 거부되면 `false`를 반환합니다.
  직전 명령·설정·bias는 그대로 유지되고, 거부 사유는 SDK log에 남습니다.
- 그 밖의 함수: 실패하면 [`Exception`](07_cpp_api_reference/types_error.md#exception--stdruntime_error)을 던집니다.
  상태 전이 함수, `get_`으로 시작하는 조회 함수, `HandManager`의 함수가 여기에 속합니다.

`Exception`은 `std::runtime_error`를 상속하고 오류 번호를 담습니다. `what()`은 로봇 핸드와 오류 번호를 앞에 붙인
메시지입니다.

다음은 예외에서 번호와 사유를 읽는 예입니다.

```cpp
try {
  hand.run();
} catch (const ah2::Exception& error) {
  const std::uint16_t code = error.code();          // 오류 번호. E202이면 202
  const char* reason       = error.what();          // "[right] [E202] cannot run hand: not connected"
  const bool reconnect     = ah2::can_reconnect(error); // 다시 연결하면 나아질 수 있는 실패인지

  // 번호·사유·재연결 여부의 처리는 애플리케이션이 결정합니다. 구조는 9.3 복구 패턴에 있습니다
}
```

- 번호: 원인과 조치는 [13. 오류 메시지와 조치](13_error_messages.md)에 있습니다. 비교할 때는
  [`error_code`](07_cpp_api_reference/types_error.md#namespace-error_code)의 상수를 사용하십시오.
- 재연결: [`can_reconnect()`](07_cpp_api_reference/types_error.md#can_reconnect)가 `true`이면 원인을 해결한 뒤 다시
  연결합니다. `false`이면 원인을 확인한 뒤 프로그램을 다시 실행하십시오.
- log: catch에서 `what()`을 애플리케이션 log에 남기십시오.
- 복구: 다음 할 일은 [`get_lifecycle()`](07_cpp_api_reference/hand.md#handget_lifecycle)로 정합니다. `Faulted`이면
  [6.9.4 Faulted에서 복구](#94-faulted에서-복구)를 따릅니다.

`set_*()` 함수와 `reset_tactile_bias()`가 거부되면 SDK가 예외의 `what()`과 같은 형식의 줄을 log에 남깁니다.
같은 거부가 반복될 때 log를 남기는 규칙은 [8.5 Log 기록](08_cpp_logging.md#5-log-기록)에 있습니다.

```text
[left] [E205] cannot set command: not homed
[left] [E107] cannot set controller config: joint impedance stiffness must be finite and in [0, 1]
```

`Faulted` 상태에서는 `set_command()`가 `Faulted` 상태로 만든 사건의 번호로 거부하고, 같은 번호가
[`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics)의 `error_code` 필드에 있습니다. `false`를 받으면
`error_code` 필드를 `can_reconnect()`에 넘겨 다시 연결할지 판단합니다.

```cpp
if (!hand.set_command(command)) {
  hand.get_diagnostics(diagnostics);
  if (diagnostics.lifecycle == ah2::HandLifecycle::Faulted) {
    const bool reconnect = ah2::can_reconnect(diagnostics.error_code);   // 다시 연결하면 나아질 수 있는 실패인지
  }
}
```

### 9.2 실패 감지

실패를 감지하는 경로는 실패의 종류에 따라 다릅니다.

- 호출한 함수의 실패: 예외나 `false` 반환. 상태 전이 함수가 실패한 뒤의 lifecycle은
  [6.2.3 전이 실패](#23-전이-실패)에 있습니다.
- 호출 사이에 생긴 실패(통신 끊김, actuator 오류 한도 등): `get_lifecycle()`이 `Faulted`를 반환합니다. 사건별
  번호는 [13.1.3 Faulted에서 거부된 호출](13_error_messages.md#13-faulted에서-거부된-호출)에 있습니다.

호출 사이에 생긴 실패는 다음 호출이 거부될 때까지 예외나 `false`로 나타나지 않습니다. 명령을 매 주기 보내는
애플리케이션에서는 `Faulted` 상태가 된 뒤의 첫 `set_command()`가 `false`를 반환합니다.
[`get_lifecycle()`](07_cpp_api_reference/hand.md#handget_lifecycle)·[`get_state()`](07_cpp_api_reference/hand.md#handget_state)·
[`get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics)는 `Faulted` 상태에서도 예외를 던지지
않으므로 주기적으로 읽어 감시하십시오.

다른 스레드가 `stop()`을 호출하면 lifecycle은 예외 없이 `Running`에서 `Connected`로 바뀝니다. 9.3.1 구조는
`lifecycle` 값을 매 주기 확인하므로 다른 스레드의 `stop()`도 감지해 다음 주기에 `run()`을 다시 호출합니다.

### 9.3 복구 패턴

복구를 어느 단계부터 수행할지는 현재 lifecycle이 결정합니다.

| Lifecycle | 재개 지점 |
|---|---|
| `Faulted` | [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) ([6.9.4 Faulted에서 복구](#94-faulted에서-복구)) |
| `Disconnected` | [`connect()`](07_cpp_api_reference/hand.md#handconnect) |
| `Connected` | [`run()`](07_cpp_api_reference/hand.md#handrun) |
| `Running` | 곧바로 명령 전송 |

전이 호출은 확인될 때까지 호출한 스레드를 멈춥니다. 최대 대기 시간은 [6.2.2 상태 전이 호출](#22-상태-전이-호출)의
제한 시간 열에 있습니다.

애플리케이션은 lifecycle을 누가 정하느냐에 따라 아래 3가지 구조로 나눌 수 있습니다. 어느 구조든 예외를 받는
catch는 하나이고, `set_command()`의 반환값은 호출한 자리에서 확인합니다.

- [직접 관리](#931-직접-관리하는-lifecycle): 애플리케이션 루프가 매 주기 `Running` 상태를 유지합니다. catch는 루프
  안에 하나입니다.
- [외부에서 관리](#932-외부에서-관리하는-lifecycle): 외부 요청이 `run`·`stop`·`disconnect`를 정합니다. 명령을 보내는
  상위 제어기가 복구 중의 중단을 허용하지 못할 때 사용합니다. catch는 요청 처리 함수에 하나입니다.
- [실패 시 종료](#933-실패-시-종료): 순서대로 호출하고 실패하면 종료합니다. catch는 전체를 감싸는 하나입니다.

예제 3개에서 `ah2::` 접두어가 없는 이름은 애플리케이션이 채울 자리이고, 필요한 항목은 각 예제 상단의 선언에
명시했습니다.

#### 9.3.1 직접 관리하는 lifecycle

직접 관리하는 구조는 매 주기 lifecycle을 확인해 남은 단계를 수행한 뒤 명령을 보내고, 첫 주기에는 같은 switch가
초기 연결까지 수행합니다. 다음 예는 `can_reconnect()`가 `true`인 실패만 다음 주기에 이어 가고, 그 밖의
실패에서는 애플리케이션 루프를 끝냅니다.

```cpp
#include <cstdint>
#include <cstdio>
#include <string>
#include <aidin_hand2/aidin_hand2.hpp>

namespace ah2 = aidin_hand2;

// ------------------------------ Application ---------------------------------
// 명령을 만드는 방법과 주기를 맞추는 방법은 application마다 다릅니다

bool shutdown_requested()
{
  // 종료 신호를 확인해 반환합니다
  return false;
}

void next_command(ah2::JointPositionCommand& command)
{
  // 이번 주기에 보낼 명령을 command.target에 채웁니다. 여기서는 Gen2·Gen2B의 고정 자세를 예로 들었습니다
  command.target = {
      0.20,  0.35,  0.10, 0.25,   // thumb   j0 j1 j2 j3
      0.08,  0.45,  0.30,         // index   j1 j2 j3
      0.04,  0.55,  0.40,         // middle
     -0.04,  0.65,  0.50,         // ring
     -0.08,  0.75,  0.60};        // baby
}

void wait_next_period()
{
  // 다음 주기까지 기다립니다
}

// ------------------------------ Control loop --------------------------------

int main()
{
  try {
    ah2::HandConfig config{"can0", ah2::HandSide::Right, ah2::HandModel::Gen2};
    config.auto_home = true;   // run()이 homing까지 처리합니다. clear_fault() 뒤에도 다시 homing합니다

    // manager가 scope를 벗어나면 소유한 hand를 파기합니다. 파기는 stop을 확인하고
    // 연결을 끊으므로 stop()·disconnect()를 따로 부르지 않아도 됩니다
    ah2::HandManager manager;
    ah2::Hand hand = manager.create(config);
    hand.set_max_effort(1000.0);   // lifecycle과 무관하므로 여기서 설정합니다

    // hand의 길이로 한 번 만들고 주기마다 target만 다시 채웁니다
    ah2::JointPositionCommand command(hand.get_description());

    // set_command()가 거부되면 Faulted의 원인 번호를 읽습니다
    ah2::Diagnostics diagnostics(hand.get_description());

    // 마지막으로 출력한 사유. 주기마다 반복되는 실패는 한 번만 출력합니다
    std::string last_error;

    // 다시 시도해도 되는 실패를 본 뒤에만 Faulted를 해제합니다
    bool retry_allowed = false;

    // 다시 시도할 실패이면 true. actuator·호출 순서·SDK 내부 실패는 주기마다 같은 이유로 실패하므로
    // 사람이 확인해야 합니다
    const auto worth_retrying = [&](std::uint16_t code, const std::string& text) {
      if (!ah2::can_reconnect(code)) {
        std::fprintf(stderr, "%s\n", text.c_str());
        return false;
      }
      // 이 주기를 건너뛰면 다음 주기의 switch가 남은 단계를 수행합니다
      retry_allowed = true;
      if (last_error != text) std::fprintf(stderr, "%s\n", text.c_str());
      last_error = text;
      return true;
    };

    while (!shutdown_requested()) {
      try {
        switch (hand.get_lifecycle()) {
          case ah2::HandLifecycle::Faulted:
            if (!retry_allowed) break;   // 아래 set_command()가 거부되면 원인 번호부터 판단합니다
            hand.clear_fault();
            hand.run();
            break;
          case ah2::HandLifecycle::Disconnected: hand.connect(); [[fallthrough]];
          case ah2::HandLifecycle::Connected:    hand.run();     break;
          case ah2::HandLifecycle::Running:      break;
        }
        next_command(command);
        if (hand.set_command(command)) {
          retry_allowed = false;
          last_error.clear();
        } else {
          // Faulted이면 error_code에 원인 번호가 있습니다. 거부 사유는 SDK log에 있습니다
          hand.get_diagnostics(diagnostics);
          const std::string text = "set_command() rejected, error_code " + std::to_string(diagnostics.error_code);
          if (!worth_retrying(diagnostics.error_code, text)) return 1;
        }
      } catch (const ah2::Exception& error) {
        if (!worth_retrying(error.code(), error.what())) return 1;
      }
      wait_next_period();
    }
  } catch (const ah2::Exception& error) {
    // 시작하지 못했습니다. config가 거부됐거나 hand를 만들지 못한 경우입니다
    std::fprintf(stderr, "%s\n", error.what());
    return 1;
  }
  return 0;
}
```

예제의 구조는 다음과 같습니다.

- try 2개: 바깥은 시작하지 못한 경우라 종료하고, 안쪽은 운전 중 실패라 다시 시도할 수 있으면 다음 주기로
  이어 갑니다. 반복되는 실패는 사유가 바뀔 때만 출력합니다.
- 운전 중 실패 2가지: 상태 전이 함수의 예외는 catch에서 `code()`로, `set_command()`의 거부는 `error_code` 필드로
  받고, 둘 다 `worth_retrying`이 `can_reconnect()`로 판단합니다.
- `Faulted` 상태를 처음 본 주기: `clear_fault()`를 바로 호출하지 않습니다. `set_command()`가 `false`를 반환하면
  `error_code` 필드의 원인 번호를 `can_reconnect()`로 먼저 판단합니다. actuator 오류면 애플리케이션 루프가 끝나고,
  통신이 끊긴 것이면 다음 주기에 `clear_fault()`부터 수행합니다.

#### 9.3.2 외부에서 관리하는 lifecycle

외부에서 관리하는 구조에서는 애플리케이션 루프가 스스로 `run()`을 호출하지 않고, 외부 요청이
`run`·`stop`·`disconnect`를 정합니다.

다음은 외부 요청을 받아 lifecycle을 전이하는 예이며, `Faulted`에서의 복구도 사용자가 `ClearFault`로 지시합니다.

```cpp
#include <cstdio>
#include <optional>
#include <string>
#include <vector>
#include <aidin_hand2/aidin_hand2.hpp>

namespace ah2 = aidin_hand2;

// ------------------------------ Application ---------------------------------
// 명령을 받고 결과를 보내는 방법은 통신 방식에 따라 다릅니다

enum class Kind { Connect, Disconnect, Run, Stop, Home, ClearFault, Command };

struct Request {
  Kind kind;
  std::vector<double> target;   // kind가 Command일 때만 씁니다. active joint 각도 [rad]
};

bool shutdown_requested()
{
  // 종료 신호를 확인해 반환합니다
  return false;
}

std::optional<Request> poll_request()
{
  // 외부에서 들어온 명령을 하나 꺼냅니다. 없으면 nullopt를 반환합니다
  return std::nullopt;
}

void send_state(const ah2::Diagnostics& diagnostics)
{
  // 현재 상태(alert, lifecycle, homing_state, error_code)를 client에 내보냅니다
}

void send_response(const Request& request, bool ok, const std::string& reason)
{
  // 명령 처리 결과를 보냅니다. 실패하면 reason에 사유가 들어 있습니다
}

void wait_next_period()
{
  // 다음 주기까지 기다립니다
}

// ------------------------------ Command loop --------------------------------

int main()
{
  try {
    ah2::HandConfig config{"can0", ah2::HandSide::Right, ah2::HandModel::Gen2};
    config.auto_home = false;   // homing 시점을 사용자가 지시하게 둡니다

    // manager가 scope를 벗어나면 소유한 hand를 파기하며 stop까지 확인합니다
    ah2::HandManager manager;
    ah2::Hand hand = manager.create(config);

    // hand의 길이로 한 번 만들고 요청마다 target만 바꿉니다
    ah2::JointPositionCommand command(hand.get_description());
    ah2::Diagnostics diagnostics(hand.get_description());

    while (!shutdown_requested()) {
      // 명령이 없는 동안에도 Faulted가 될 수 있으므로 상태는 계속 내보냅니다.
      // get_diagnostics()는 Faulted에서도 예외를 던지지 않습니다
      hand.get_diagnostics(diagnostics);
      send_state(diagnostics);

      if (auto request = poll_request(); request) {
        try {
          bool accepted = true;
          switch (request->kind) {
            case Kind::Connect:    hand.connect();                     break;
            case Kind::Disconnect: hand.disconnect();                  break;
            case Kind::Run:        hand.run();                         break;
            case Kind::Stop:       hand.stop();                        break;
            case Kind::Home:       hand.home();                        break;
            case Kind::ClearFault: hand.clear_fault();                 break;
            case Kind::Command:
              command.target = request->target;   // 길이가 다르면 set_command()가 거부합니다
              accepted = hand.set_command(command);
              break;
          }
          // 거부 사유는 이 프로그램의 SDK log에 남습니다
          send_response(*request, accepted, accepted ? "" : "command rejected, see the SDK log");
        } catch (const ah2::Exception& error) {
          // 재시도하지 않고 사유를 보냅니다. 다시 시도할지는 사용자가 정합니다
          send_response(*request, false, error.what());
        }
      }
      wait_next_period();
    }
  } catch (const ah2::Exception& error) {
    std::fprintf(stderr, "%s\n", error.what());
    return 1;
  }
  return 0;
}
```

#### 9.3.3 실패 시 종료

한 번 실행하고 끝나는 프로그램(homing만 하는 캘리브레이션, 정해진 자세 재생 등)은 전체를 하나의 `try`로
감싸고, 실패하면 원인을 해결한 뒤 다시 실행합니다.

다음은 logging 설정부터 종료까지 순서대로 호출하는 예입니다. AIDIN Hand Gen2가 실제로 움직이므로
`target`과 effort 상한은 환경에 맞게 변경하십시오. log 설정은 [8. C++ 로깅](08_cpp_logging.md)에
있습니다.

```cpp
#include <chrono>
#include <cstdio>
#include <thread>
#include <aidin_hand2/aidin_hand2.hpp>

namespace ah2 = aidin_hand2;

int main()
{
  ah2::set_log_level(ah2::LogLevel::Info);
  ah2::set_log_directory("/var/log/my_robot");   // log 파일 폴더. 기본값은 ~/.aidin_hand/log

  // main을 벗어날 때 소유한 hand를 파기하며 stop까지 확인하므로,
  // 예외로 빠져나온 경로에서도 actuator가 토크를 낸 채 남지 않습니다
  ah2::HandManager manager;
  int exit_code = 0;

  try {
    ah2::HandConfig config{"can0", ah2::HandSide::Right, ah2::HandModel::Gen2};
    config.auto_home = true;

    ah2::Hand hand = manager.create(config);
    hand.connect();
    hand.set_max_effort(1000.0);
    hand.run();                          // homing까지 여기서 끝납니다

    ah2::JointPositionCommand command(hand.get_description());
    command.target = {
        0.20,  0.35,  0.10, 0.25,   // thumb   j0 j1 j2 j3
        0.08,  0.45,  0.30,         // index   j1 j2 j3
        0.04,  0.55,  0.40,         // middle
       -0.04,  0.65,  0.50,         // ring
       -0.08,  0.75,  0.60};        // baby
    if (hand.set_command(command)) {
      std::this_thread::sleep_for(std::chrono::seconds(1));
    } else {
      exit_code = 1;                     // 거부 사유는 SDK log에 남습니다
    }
  } catch (const ah2::Exception& error) {
    std::fprintf(stderr, "%s\n", error.what());   // console에도 사유를 남깁니다
    exit_code = 1;
  }

  ah2::flush_log();
  return exit_code;
}
```

### 9.4 Faulted에서 복구

`Faulted` 상태에서 호출할 수 있는 상태 전이 함수는 [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault)·
[`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect)뿐입니다. 다시 제어하려면 다음 순서를 따릅니다.

1. `error_code` 필드로 `Faulted` 상태로 만든 원인을 확인하고, [13. 오류 메시지와 조치](13_error_messages.md)의
   조치로 해결합니다.
2. `clear_fault()`를 호출합니다. 성공하면 `Connected` 상태입니다.
3. `run()`을 호출합니다. `auto_home` 필드가 `false`이면 [`home()`](07_cpp_api_reference/hand.md#handhome)도
   호출해야 `Idle`이 아닌 명령이 받아들여집니다.

```cpp
hand.clear_fault();   // 성공하면 Connected
hand.run();           // auto_home=true이면 homing까지 여기서 끝납니다
```

- `Faulted` 상태에서 호출한 `clear_fault()`가 실패하면 실패한 번호가 새 `error_code`가 되고 `Faulted` 상태로
  남습니다. 명령은 `Idle`이고, 실패가 E3xx가 아니면 `homing_state` 필드도 `NotRun`입니다. 원인을 해결한 뒤 다시
  호출하십시오.
- SDK는 `Faulted` 상태를 스스로 해제하지 않습니다. 자동으로 다시 시도하려면 9.3.1처럼 애플리케이션이
  `error_code` 필드를 `can_reconnect()`에 넘겨 판단하고 `clear_fault()`를 호출합니다.
- `max_effort` 값, controller 설정, tactile bias는 유지됩니다.

`Connected` 상태에서 호출한 `clear_fault()`는 연결을 유지한 채 actuator 오류만 해제하고, `homing_state` 필드는
바꾸지 않습니다. `run()`이 E502로 거부되면 이 방법으로 actuator 오류를 해제합니다.

### 9.5 프로그램이 끝날 때

`HandManager`가 scope를 벗어나거나 [`destroy()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy)·
[`destroy_all()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy_all)을 호출하면 SDK가 stop을 확인한
뒤 연결을 끊습니다. 파기하지 않고 `exit()`나 잡지 않은 예외로 끝날 때의 동작은
[`~HandManager()`](07_cpp_api_reference/hand_manager.md#handmanagerhandmanager-1)에 있습니다.

애플리케이션이 처리기를 설치하지 않은 종료·일시 정지·crash signal을 받으면 SDK가 `Running` 상태인 hand에 stop을
보낸 뒤 signal의 기본 동작을 따릅니다. signal별 동작은 [`connect()`](07_cpp_api_reference/hand.md#handconnect)에
있습니다.

애플리케이션이 처리기를 설치했으면 처리기는 종료 요청만 기록하고, 애플리케이션 루프가 끝난 뒤 `HandManager`가
소멸하게 하십시오.

```cpp
std::atomic<bool> g_shutdown{false};

int main()
{
  for (const int signal_number : {SIGINT, SIGTERM, SIGHUP, SIGTSTP}) {
    std::signal(signal_number, [](int) { g_shutdown.store(true); });
  }
  ah2::HandManager manager;
  // ... while (!g_shutdown.load()) { ... }
}
```

> [!WARNING]
> 다음 경우에는 SDK가 stop을 보낼 수 없어 actuator가 마지막 명령을 유지할 수 있습니다. 이때 로봇 핸드를
> 멈추려면 로봇 핸드의 전원을 차단해야 합니다.
>
> - `SIGKILL`·`SIGSTOP`을 받거나 `_exit()`로 끝남
> - 디버거가 프로그램을 일시 정지함
> - 제어·통신 루프의 스레드 안에서 crash가 발생함
> - PC 전원이 꺼지거나 CAN cable·adapter가 분리됨

> [!TIP]
> 이 장의 내용은 다음 예제로 확인할 수 있습니다. `18`·`19`·`20` 예제가 9.3의 구조 3가지에 각각 대응합니다.
>
> - [`17_fault_recovery.cpp`](../../cpp/examples/17_fault_recovery.cpp): 명령 루프에서 `set_command()`가
>   `false`를 반환하면 `error_code` 필드와 `can_reconnect()`로 판단해 `clear_fault()`로 복구하고 명령을 다시
>   보냅니다. 다시 시도하기 전의 대기 시간을 1초에서 10초까지 늘립니다.
> - [`18_self_managed.cpp`](../../cpp/examples/18_self_managed.cpp): 9.3.1의 구조입니다. 첫 cycle이 초기 연결을
>   수행합니다.
> - [`19_external_server.cpp`](../../cpp/examples/19_external_server.cpp) ·
>   [`19_external_client.cpp`](../../cpp/examples/19_external_client.cpp): 9.3.2의 구조입니다. server를 먼저
>   실행하십시오.
> - [`20_exit_on_failure.cpp`](../../cpp/examples/20_exit_on_failure.cpp): 9.3.3의 구조입니다.
>   [`HandManager`](07_cpp_api_reference/hand_manager.md#handmanager)를 `try` 밖에 선언합니다.
