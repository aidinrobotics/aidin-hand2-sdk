[← AIDIN Hand Gen2 SDK](../../README.ko.md) | [English](../en/06_cpp_usage_guide.md) | 한국어

# C++ 사용 가이드

AIDIN Hand Gen2는 5 손가락을 actuator 16개로 joint 21개(active 16 + passive 5)를 움직이는 로봇
핸드이고, 손끝, 손마디, 손바닥에 촉각 센서가 있습니다. 이 문서는 SDK를 user 애플리케이션에 연결해
제어하는 방법을 설명합니다.
</br>type 구성과 설정에서 시작해 상태 전이, homing, 제어 설정, 명령, kinematics, 관측, 진단, 오류 처리 순으로
다룹니다. 먼저 [빌드와 설치](05_sdk_build_and_install.md)를 마치십시오.

모든 심볼은 `aidin_hand2` namespace에 있고, 이 문서의 코드는 `ah2`를 alias로 씁니다. 심볼과 필드 목록은
[API 레퍼런스](07_cpp_api_reference.md)에 있습니다.

각 장 끝에는 장에서 설명한 내용을 실행해 확인하는 예제를 적었습니다. 예제는
[`cpp/examples/`](../../cpp/examples)에 있고 SDK를 빌드할 때 함께 만들어지므로, `cpp/build/` 아래의
같은 이름 실행 파일을 실행하면 됩니다. 인자는 왼손·오른손 구분, interface, hand model 세 개이고,
기본값은 `right`·`can0`·`gen2`입니다.

```bash
./cpp/build/04_homing left can0 gen2b      # [right|left] [interface] [gen2|gen2b]
```

모든 예제는 결과를 터미널에 출력하고, `Ctrl-C`나 `Ctrl-Z`를 받으면 진행 중인 반복을 중단한 뒤 quick stop을
확인하고 연결을 끊고 종료합니다. 예제마다 첫 주석에 확인 대상과 AIDIN Hand Gen2가 실제로 움직이는지를
적었으므로 실행 전에 읽으십시오.

## 목차

&nbsp;&nbsp;[**1. HandManager와 Hand**](#1-handmanager와-hand)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[1.1 타입](#11-타입)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[1.2 HandConfig](#12-handconfig)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[1.2.1 연결 방식](#121-연결-방식)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[1.2.2 안전 정책](#122-안전-정책)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[1.3 생성과 소멸](#13-생성과-소멸)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[1.4 HandDescription](#14-handdescription)<br>
&nbsp;&nbsp;[**2. Lifecycle**](#2-lifecycle)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[2.1 Lifecycle 상태](#21-lifecycle-상태)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[2.2 상태 전이 호출](#22-상태-전이-호출)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[2.3 전이 확인](#23-전이-확인)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[2.3.1 확인 기준](#231-확인-기준)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[2.3.2 확인 실패](#232-확인-실패)<br>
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
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[7.1 ActuatorState](#71-actuatorstate)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[7.2 JointState](#72-jointstate)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[7.3 TactileState](#73-tactilestate)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[7.4 CommandedState](#74-commandedstate)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[7.4.1 제어 주체](#741-제어-주체source)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[7.4.2 명령과 actuator에 보낸 값](#742-명령과-actuator에-보낸-값targetsetpoint)<br>
&nbsp;&nbsp;[**8. Diagnostics**](#8-diagnostics)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.1 Actuator 오류](#81-actuator-오류)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.2 통신 끊김](#82-통신-끊김)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.3 Diagnostics 기록](#83-diagnostics-기록)<br>
&nbsp;&nbsp;[**9. 오류 처리**](#9-오류-처리)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.1 예외](#91-예외)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.2 실패 감지](#92-실패-감지)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.3 복구 패턴](#93-복구-패턴)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.3.1 직접 관리하는 lifecycle](#931-직접-관리하는-lifecycle)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.3.2 외부에서 관리하는 lifecycle](#932-외부에서-관리하는-lifecycle)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.3.3 실패 시 종료](#933-실패-시-종료)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.4 Faulted에서 복구](#94-faulted에서-복구)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.5 프로그램이 끝날 때](#95-프로그램이-끝날-때)

## 1. HandManager와 Hand

### 1.1 타입

SDK는 [`HandManager`](07_cpp_api_reference/hand_manager.md#handmanager)와 [`Hand`](07_cpp_api_reference/hand.md#hand)를 통해 AIDIN Hand Gen2에 접근합니다.

| 타입 | 설명 |
|---|---|
| `HandManager` | `HandCore`를 생성하고 파기하는 factory. `Hand`를 반환합니다 |
| `Hand` | `HandCore` 하나를 가리키는 handle. 연결·제어·설정·조회를 수행합니다 |

`HandCore`는 CAN FD 통신을 통해 AIDIN Hand Gen2를 제어하는 내부 클래스입니다. public header에 정의가 없어 직접
생성하거나 참조할 수 없고, `HandManager`가 소유하며 `destroy()`로 파기합니다.

### 1.2 HandConfig

[`HandConfig`](07_cpp_api_reference/types_config.md#handconfig)는 `Hand`의 동작을 설정합니다. `interface_name`, `hand_side`, `hand_model`
필드는 생성자 인자이고, 나머지 필드는 기본값이 있습니다.

다음은 모든 필드를 명시하여 config를 구성하는 예입니다.

```cpp
// 기본값이 아니라 설정 예시입니다. 기본값은 아래 표에 있습니다.
ah2::HandConfig config{"can0", ah2::HandSide::Left, ah2::HandModel::Gen2};  // 생성자 인자 3개는 필수
config.auto_home             = false;
config.rt_cpu_affinity       = -1;
config.disabled_actuators    = {};                                   // 예: {3, 7}
config.connection_mode       = ah2::ConnectionMode::HandAndTactile;
config.hand_safety_policy    = ah2::SafetyPolicy::Safe;
config.tactile_safety_policy = ah2::SafetyPolicy::Safe;
```

| 필드 | 타입 | 기본값 | 설명 |
|---|---|---|---|
| `interface_name` | `std::string` | 필수 | CAN interface 이름 |
| `hand_side` | [`HandSide`](07_cpp_api_reference/types_description.md#enum-handside) | 필수 | 로봇 핸드 좌우 구분 (왼손/오른손) |
| `hand_model` | [`HandModel`](07_cpp_api_reference/types_description.md#enum-handmodel) | 필수 | 로봇 핸드 모델 (`Gen2`/`Gen2B`) |
| `auto_home` | `bool` | `true` | [`run()`](07_cpp_api_reference/hand.md#handrun)의 자동 homing 여부.</br> `homing_state` 값이 `Succeeded`가 아닐 때만 수행 |
| `rt_cpu_affinity` | `int` | `-1` | 제어·통신 루프를 실행하는 스레드를 고정할 CPU 번호.</br> `-1`은 고정 안 함 |
| `disabled_actuators` | `std::vector<int>` | `{}` | 사용하지 않을 [actuator 인덱스](07_cpp_api_reference/types_description.md#actuator-인덱스) |
| `connection_mode` | [`ConnectionMode`](07_cpp_api_reference/types_config.md#enum-connectionmode) | `HandAndTactile` | SDK가 쓰는 CAN 프레임. [6.1.2.1 연결 방식](#121-연결-방식) |
| `hand_safety_policy` | [`SafetyPolicy`](07_cpp_api_reference/types_config.md#enum-safetypolicy) | `Safe` | actuator 오류를 다루는 엄격도. [6.1.2.2 안전 정책](#122-안전-정책) |
| `tactile_safety_policy` | [`SafetyPolicy`](07_cpp_api_reference/types_config.md#enum-safetypolicy) | `Safe` | tactile 프레임 끊김을 다루는 엄격도. [6.1.2.2 안전 정책](#122-안전-정책) |

`interface_name` 필드가 비었거나 `hand_side`·`hand_model` 필드가 정의되지 않은 값이면 생성자가 E101~E103
예외를 던집니다. 제어·통신 루프는 500 Hz로 고정되어 있습니다.

`disabled_actuators` 필드는 전원을 인가하지 않을 actuator를 지정합니다. 물리적으로 없는 actuator 또는
고장으로 당장 사용하지 않을 actuator를 제외하고 구동할 때 사용합니다. 지정한 actuator는 homing과 오류
감시에서도 제외됩니다. homing은 지정하지 않은 actuator가 모두 enable되어야 성공하므로, 응답하지 않는
actuator는 이 필드에 넣으십시오. 되도록 **finger 단위**로 지정하십시오. `0`~`15` 밖의 인덱스는 `create()`가
무시하고 `disabled_actuators: ignoring out-of-range index <index>` warning log를 남깁니다.

#### 1.2.1 연결 방식

로봇 핸드는 actuator 프레임 4개와 tactile 프레임 8개(finger 5개, palm 3개)를 보냅니다. `connection_mode`
필드는 이 중 SDK가 쓰는 프레임을 정합니다.

| `connection_mode` | 쓰는 프레임 | 쓰는 경우 |
|---|---|---|
| `HandAndTactile` | actuator 프레임 4개와 tactile 프레임 8개 | 기본값. tactile 센서가 있는 로봇 핸드 |
| `HandOnly` | actuator 프레임 4개 | tactile 센서가 없거나 tactile 값을 쓰지 않을 때 |
| `TactileOnly` | tactile 프레임 8개 | actuator를 움직이지 않고 tactile 값만 읽을 때 |

[`connect()`](07_cpp_api_reference/hand.md#handconnect)는 쓰는 프레임이 모두 한 번 이상 도착해야 성공하고,
통신 끊김도 쓰는 프레임으로만 판정합니다([6.8.2 통신 끊김](#82-통신-끊김)). `HandAndTactile`에서 tactile
프레임을 기다릴지와 끊겼을 때의 동작은 `tactile_safety_policy` 필드가 정합니다.

`TactileOnly`는 actuator를 제어하지 않으므로 [`run()`](07_cpp_api_reference/hand.md#handrun)·
[`home()`](07_cpp_api_reference/hand.md#handhome)을 E104로 거부합니다. tactile 프레임 하나만 와도 연결되고,
tactile 프레임이 끊겨도 `Faulted` 상태가 되지 않습니다.

#### 1.2.2 안전 정책

`hand_safety_policy` 필드는 actuator 오류를, `tactile_safety_policy` 필드는 tactile 프레임 끊김을 얼마나
엄격하게 다룰지 정합니다. 값은 둘 다 [`SafetyPolicy`](07_cpp_api_reference/types_config.md#enum-safetypolicy)의
`LooseSafe`·`Safe`·`StrictSafe`이고 기본값은 `Safe`입니다.

`hand_safety_policy` 필드는 actuator 오류를 다음과 같이 다룹니다. 표의 "운전 중"은 `lifecycle` 필드가 `Running`인
동안이고, 한 번의 운전은 `Running` 상태에 들어가서 나올 때까지입니다.

| actuator 오류 | `LooseSafe` | `Safe` | `StrictSafe` |
|---|---|---|---|
| `run()`·`home()` 시작 때 있음 | 해제하고 진행 | 거부(E502) | 거부(E502) |
| 운전 중 3번째 | 계속 운전 | `Faulted`(E507) | `Faulted`(E507) |
| 운전 중 100 ms 안에 안 풀림 | 계속 운전 | `Faulted`(E506) | `Faulted`(E506) |
| [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) 뒤 남음 | 성공 | 실패(E506) | 실패(E506) |

- `Safe`는 `UnderVoltageError`만 다르게 다룹니다. 시작 때 해제하고 진행하고, 세지 않고, 1000 ms까지 기다리고,
  `clear_fault()` 뒤 남아도 성공합니다.
- 오류 없이 enable이 풀린 것(`EnableLost`)도 오류로 셉니다. 횟수는 `Running` 상태에 들어갈 때마다 0부터 셉니다.
- 운전 중 오류를 보고한 actuator가 어떻게 다뤄지는지는 [6.8.1 Actuator 오류](#81-actuator-오류)에 있습니다.

`tactile_safety_policy` 필드는 tactile 프레임 끊김을 다루고, `connection_mode`가 `HandAndTactile`일 때만
쓰입니다.

| tactile 프레임 | `LooseSafe` | `Safe` | `StrictSafe` |
|---|---|---|---|
| `connect()` | 기다리지 않음 | 8개를 기다림 | 8개를 기다림 |
| `run()`·`home()` 시작 때 끊겨 있음 | 진행 | 거부(E403) | 거부(E403) |
| 운전 중 끊김 | warning log | warning log | `Faulted`(E403) |

> [!WARNING]
> `hand_safety_policy`가 `LooseSafe`이면 actuator 오류가 반복되어도 로봇 핸드가 멈추지 않습니다. 개발과 하드웨어
> 점검에만 쓰십시오. 연결할 때 warning log가 남습니다.

### 1.3 생성과 소멸

[`create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate)는 `HandCore`를 생성한 뒤 해당 `HandCore`를 가리키는 `Hand`를
반환합니다. CAN 연결은 [`connect()`](07_cpp_api_reference/hand.md#handconnect)가 수행합니다.

```cpp
ah2::HandManager manager;
ah2::Hand hand = manager.create(config);
```

`Hand`는 복사할 수 없고 이동만 할 수 있습니다. `create()` 한 번에 handle이 하나이므로, 다른 함수에 넘길 때는
참조로 넘기십시오.

```cpp
void grip(ah2::Hand& hand);   // Hand를 쓰는 함수는 참조로 받습니다
```

- [`destroy()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy)·[`destroy_all()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy_all)·manager 소멸 뒤에는 파기된 `HandCore`를 가리키던 `Hand`가 무효가
  되고, 메서드를 호출하면 E207 예외를 던집니다.
- `destroy()`는 `Running`인 hand의 actuator quick stop을 확인하고 연결을 끊은 뒤 `HandCore`를 파기하므로,
  `destroy()` 앞의 [`stop()`](07_cpp_api_reference/hand.md#handstop)·[`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect)는
  생략해도 됩니다. 파기하지 않고 프로그램이 끝나는 경우는 [6.9.5 프로그램이 끝날 때](#95-프로그램이-끝날-때)에 있습니다.
- `Hand`의 메서드는 여러 스레드에서 호출할 수 있습니다. 상태 전이 함수는 한 번에 하나씩 실행되고,
  `stop()`·`disconnect()`는 다른 스레드에서 기다리던 [`run()`](07_cpp_api_reference/hand.md#handrun)·
  [`home()`](07_cpp_api_reference/hand.md#handhome)을 E203으로 끝냅니다.

`HandManager` 하나가 다수의 `HandCore`를 소유할 수 있습니다. 로봇 핸드 두 대를 함께 사용하려면
`interface_name`과 `hand_side` 필드가 다른 config로 `create()`를 두 번 호출하십시오. hand마다
`HandCore`와 제어·통신 루프가 따로 있어 서로 독립적으로 동작하고, `destroy_all()`이나 manager
소멸은 소유한 `HandCore`를 모두 파기합니다.

### 1.4 HandDescription

[`HandDescription`](07_cpp_api_reference/types_description.md#handdescription)은 hand model의 배열 구성입니다.
상태·명령·설정·진단·kinematics의 배열은 모두 `std::vector`이고, 길이와 순서는 그 hand의 `HandDescription`이
정합니다. 배열의 개수는 숫자로 쓰지 말고 `HandDescription`에서 읽으십시오.

`HandDescription`은 `Hand`의 [`get_description()`](07_cpp_api_reference/hand.md#handget_description)으로
읽습니다. model은 `HandConfig`의 `hand_model` 필드에서 오므로 `connect()` 전에도 읽을 수 있습니다. 명령과 상태는
다음과 같이 `HandDescription`으로 만듭니다.

```cpp
const ah2::HandDescription& description = hand.get_description();

ah2::JointPositionCommand command(description);   // target은 active_joint_count개의 0
ah2::HandState state(description);                // 모든 배열이 그 model의 길이
```

| 필드 | 정하는 것 | Gen2·Gen2B |
|---|---|---|
| `actuator_count` | actuator 명령, `ActuatorState`, max effort, `actuator_health`의 길이 | 16 |
| `joint_count` | `JointState`의 길이(passive joint 포함) | 21 |
| `active_joint_count` | joint 명령과 `stiffness`의 길이 | 16 |
| `taxel_count` | `TactileState`의 길이 | 143 |
| `actuator_names` · `joint_names` | actuator·joint 배열의 인덱스마다 이름 | `thumb_actuator0`, `thumb_joint0` 등 |
| `active_joints` | active joint마다 joint 인덱스 | `0, 1, 2, 3, 5, 6, 7, 9, …` |
| `tactile_areas` | 그 hand가 가진 tactile 영역, 버퍼 순서 | `Thumb`~`Baby`, `Palm` |
| `frame_names` | `link_health`의 순서와 프레임 이름 | 12개 |

hand 없이 읽을 때는 free function [`get_description()`](07_cpp_api_reference/types_description.md#get_description)에
`HandModel`을 넘깁니다. 두 함수는 같은 model에 같은 객체의 참조를 반환하고, 그 객체는 프로그램이 끝날 때까지
유효합니다. `HandModel`에 정의되지 않은 값을 넘기면 free function이 E103 예외를 던집니다.

```cpp
const ah2::HandDescription& description = ah2::get_description(ah2::HandModel::Gen2B);
```

model이 다른 로봇 핸드 두 대도 한 프로그램에서 함께 사용할 수 있습니다. 배열과 명령은 hand마다 그 hand의
`get_description()`으로 만들고, 두 hand가 공유하지 않습니다.

```cpp
ah2::HandConfig left_config{"can0", ah2::HandSide::Left, ah2::HandModel::Gen2};
ah2::HandConfig right_config{"can1", ah2::HandSide::Right, ah2::HandModel::Gen2B};
ah2::Hand left  = manager.create(left_config);
ah2::Hand right = manager.create(right_config);

ah2::JointPositionCommand left_command(left.get_description());
ah2::JointPositionCommand right_command(right.get_description());
ah2::HandState left_state(left.get_description());
ah2::HandState right_state(right.get_description());
```

명령과 설정의 배열 길이가 그 hand의 `HandDescription`과 다르면 SDK가 E109 예외를 던집니다. Gen2와 Gen2B는 배열의
길이와 순서가 같고 kinematics가 다르므로, kinematics 함수에는 hand마다 그 hand의 `hand_model` 값을
넘기십시오([6.6 Kinematics](#6-kinematics)).

> [!TIP]
> 이 장의 내용은 다음 예제로 확인할 수 있습니다.
>
> - [`01_create_and_destroy.cpp`](../../cpp/examples/01_create_and_destroy.cpp): 자원은
>   `HandManager`가 소유하고 `Hand`는 이동만 할 수 있는 handle이며, `destroy()` 호출 뒤에는 그 handle이
>   E207 예외를 던집니다. 로봇 핸드 없이도 실행됩니다.
> - [`02_two_hands.cpp`](../../cpp/examples/02_two_hands.cpp): `HandManager` 하나로 로봇 핸드 두
>   개를 만들고, 각 로봇 핸드의 cycle이 서로 무관하게 진행되는 것을 출력합니다.

## 2. Lifecycle

### 2.1 Lifecycle 상태

[`Hand`](07_cpp_api_reference/hand.md#hand)의 lifecycle은 [`HandLifecycle`](07_cpp_api_reference/types_state.md#enum-handlifecycle) enum에 정의된 다음 4개 상태 중 하나입니다. 현재
lifecycle은 [`get_lifecycle()`](07_cpp_api_reference/hand.md#handget_lifecycle)로 확인합니다.</br></br>

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/lifecycle/lifecycle_dark.svg">
  <img src="../assets/lifecycle/lifecycle.svg" alt="Hand lifecycle 상태 전이">
</picture>

| 상태 | 설명 |
|---|---|
| `Disconnected` | CAN socket이 열리지 않은 상태입니다. `create()` 직후와 `disconnect()` 완료 후의 상태입니다. |
| `Connected` | CAN socket이 열려 있고 로봇 핸드의 프레임을 받지만 아무것도 보내지 않아 토크가 없는 상태입니다. `stop()`이 quick stop을 확인한 뒤에도 이 상태입니다. |
| `Running` | actuator enable이 확인되어 제어 명령을 보내는 상태입니다. `set_command()`는 `Running`에서만 동작합니다. |
| `Faulted` | 오류로 SDK가 통신과 제어를 멈춘 상태입니다. `clear_fault()`나 `disconnect()`로만 나갈 수 있습니다. |

`lifecycle`은 요청한 값이 아니라 관측한 값입니다. 예를 들어 `run()`이 enable을 확인하기 전에는 `Connected`입니다.
`Faulted` 상태는 SDK만 만들며, 어떤 사건이 `Faulted` 상태를 만드는지는 [6.9.2 실패 감지](#92-실패-감지)에 있습니다.

### 2.2 상태 전이 호출

상태 전이 함수는 요청한 동작이 확인될 때까지 기다린 뒤 반환합니다.

| 메서드 | 호출 가능 상태 | 성공 후 상태 | 확인 기준 | 제한 시간 |
|---|---|---|---|---|
| [`connect()`](07_cpp_api_reference/hand.md#handconnect) | `Disconnected` | `Connected` | 쓰는 프레임이 모두 도착 | 10 s |
| [`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect) | 모든 상태 | `Disconnected` | `Running`이었으면 quick stop | 1000 ms |
| [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) | `Connected` · `Faulted` | `Connected` | (`Faulted`였으면 재연결) → actuator 오류 해제 | 10 s + 1000 ms |
| [`run()`](07_cpp_api_reference/hand.md#handrun) | `Connected` | `Running` | actuator enable | 4000 ms |
| [`stop()`](07_cpp_api_reference/hand.md#handstop) | `Running` | `Connected` | quick stop | 1000 ms |
| [`home()`](07_cpp_api_reference/hand.md#handhome) | `Connected` · `Running` | `Running` | actuator enable과 homing 완료 | 단계별 ([E504](13_error_messages.md#6-e5xx-actuator)) |

- 호출 가능 상태가 아니면 E2xx 예외를 던집니다([13.3 E2xx 호출 순서](13_error_messages.md#3-e2xx-호출-순서)).
- `Faulted` 상태에서는 `clear_fault()`·`disconnect()`만 허용되고, 다른 함수는 `Faulted` 상태로 만든 사건의 번호로
  거부됩니다([13.1.3 Faulted에서 거부된 호출](13_error_messages.md#13-faulted에서-거부된-호출)).
- `auto_home=true`이고 `homing_state` 필드가 `Succeeded`가 아니면 `run()`이 homing까지 수행하고, `home()`과 같은 제한
  시간이 적용됩니다.
- `connect()` 뒤 1초 안에 호출한 `run()`·`home()`·`clear_fault()`는 첫 프레임에서 1초가 지날 때까지 기다립니다.
  SDK가 이 1초 동안 오지 않은 프레임과 데이터를 보내지 않은 actuator를 빠진 것으로 판정하기 때문입니다.
- 성공 후 상태가 이미 확인되어 있으면 아무것도 하지 않고 성공합니다(`Connected`에서 `connect()`, `Disconnected`에서
  `disconnect()`, `Running` 상태에서 `run()`, `Connected` 상태에서 `stop()`). 전이를 요청했지만 아직 확인되지 않았으면
  확인을 기다립니다.

`home()`의 절차는 [6.3 Homing](#3-homing)에, 상태 전이가 적용 중인 명령에 미치는 영향은
[6.5.3 명령 유지](#53-명령-유지)에 있습니다.

> [!NOTE]
> 다음 함수는 lifecycle과 관계없이 `Faulted`를 포함한 모든 상태에서 호출할 수 있습니다.
>
> - [`set_max_effort()`](07_cpp_api_reference/hand.md#handset_max_effort)·[`get_max_effort()`](07_cpp_api_reference/hand.md#handget_max_effort)
> - [`set_controller_config()`](07_cpp_api_reference/hand.md#handset_controller_config)·[`get_joint_position_config()`](07_cpp_api_reference/hand.md#handget_joint_position_config)·[`get_joint_impedance_config()`](07_cpp_api_reference/hand.md#handget_joint_impedance_config)
> - [`get_lifecycle()`](07_cpp_api_reference/hand.md#handget_lifecycle)·[`get_state()`](07_cpp_api_reference/hand.md#handget_state)·[`get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics)·[`get_hand_info()`](07_cpp_api_reference/hand.md#handget_hand_info)
> - [`get_command_mode()`](07_cpp_api_reference/hand.md#handget_command_mode)·[`get_tactile_bias()`](07_cpp_api_reference/hand.md#handget_tactile_bias)
>
> [`set_command()`](07_cpp_api_reference/hand.md#handset_command)는 lifecycle을 변경하지는 않지만 `Running`에서만 호출할 수
> 있으며, `Idle`을 제외한 명령은 `homing_state` 값이 `Succeeded`여야 합니다. 자세한 조건은
> [6.5.2 검사와 clamp](#52-검사와-clamp)를 참고하십시오. tactile bias를 바꾸는 두 함수는 `Connected`·`Running` 상태에서
> 호출할 수 있습니다([6.7.3 TactileState](#73-tactilestate)).

### 2.3 전이 확인

상태 전이 함수는 전이 요청을 보낸 뒤 실제 동작이 확인될 때까지 대기합니다. 확인이 완료되어야
함수가 성공적으로 반환합니다. 함수별 확인 대상은 다음과 같습니다.

- `connect()`는 `connection_mode`가 쓰는 프레임이 도착하는지 확인합니다.
- `run()`은 로봇 핸드를 검사한 뒤 actuator가 enable되었는지 확인합니다.
- `home()`은 `run()`과 같은 검사 뒤 actuator enable과 homing 완료를 확인합니다.
- `stop()`과 `disconnect()`는 actuator가 quick stop에 도달했는지 확인합니다.
- `clear_fault()`는 `Faulted`였으면 프레임이 다시 도착하는지 확인하고, 그다음 actuator 오류가 해제되었는지
  확인합니다.

제한 시간은 [6.2.2 상태 전이 호출](#22-상태-전이-호출)의 표를 따릅니다.

#### 2.3.1 확인 기준

▪ **연결** (`connect()`, `Faulted` 상태에서의 `clear_fault()`)

- `HandAndTactile`은 actuator 프레임 4개와 tactile 프레임 8개가 모두 한 번 이상 도착해야 성공합니다.
  `tactile_safety_policy`가 `LooseSafe`이면 actuator 프레임 4개만 기다립니다.
- `HandOnly`는 actuator 프레임 4개, `TactileOnly`는 tactile 프레임 하나가 도착해야 성공합니다.
- 기다리는 동안 1초마다 info log가 남고, 10초 안에 도착하지 않으면 E401 메시지에 빠진 프레임 이름이
  적힙니다.

▪ **시작 검사** (`run()`, `home()`)

다음 중 하나라도 해당하면 아무것도 바꾸지 않고 거부합니다.

- tactile 프레임이 끊겨 있음(E403). `tactile_safety_policy`가 `Safe`·`StrictSafe`일 때입니다.
- 데이터를 보내지 않은 actuator가 있음(E501)
- `hand_safety_policy`가 허용하지 않는 오류를 보고한 actuator가 있음(E502). 허용하는 오류는 enable하면서
  해제합니다.

▪ **enable** (`run()`)

- `disabled_actuators` 필드에 지정된 actuator와 오류를 보고한 actuator는 확인 대상에서 제외합니다.
- 남은 actuator가 모두 Operation Enabled에 도달해야 확인에 성공합니다.
- `home()`은 더 엄격합니다. `disabled_actuators` 필드에 넣지 않은 actuator가 모두 enable되어야 합니다.

▪ **quick stop** (`stop()`, `disconnect()`)

- `disabled_actuators` 필드에 지정된 actuator, 이번 연결에서 한 번도 동작하지 않은 actuator, 오류를 보고한
  actuator는 확인 대상에서 제외합니다. 셋 모두 해제할 토크가 없기 때문입니다.
- 남은 actuator가 모두 quick stop 상태에 도달해야 확인에 성공합니다.

▪ **오류 해제** (`clear_fault()`)

- 데이터를 보내지 않은 actuator가 있으면 해제하지 않고 E501로 실패합니다.
- 오류를 보고한 actuator가 모두 오류를 해제하면 성공합니다. `hand_safety_policy`가 허용하는 오류만 남으면
  warning log를 남기고 성공합니다.

#### 2.3.2 확인 실패

제한 시간 안에 확인되지 않으면 상태 전이 함수는 예외를 던집니다. 그 뒤의 동작은 함수에 따라 다릅니다.

| 메서드 | 실패하면 | 실패 뒤 lifecycle |
|---|---|---|
| `connect()` | socket을 닫음 | `Disconnected` |
| `disconnect()` | 그래도 연결을 끊고 예외를 던짐 | `Disconnected` |
| `clear_fault()` | `Connected`에서 호출: 그대로<br>`Faulted`에서 호출: 실패한 번호가 새 원인([6.9.4 Faulted에서 복구](#94-faulted에서-복구)) | `Connected`<br>`Faulted` |
| `run()` | 명령 `Idle` → quick stop 확인 | `Connected` |
| `stop()` | actuator가 마지막 명령을 유지하고 있을 수 있음 | `Faulted` |
| `home()` | `homing_state` `Failed` → 명령 `Idle` → quick stop 확인 | `Connected` |

- `run()`·`home()`이 quick stop까지 확인하지 못하면 `Faulted` 상태가 됩니다. 번호는 E402나 E505이고, 메시지에 처음
  실패한 사유가 함께 적힙니다.
- 기다리는 동안 `Faulted` 상태가 되면 제한 시간까지 기다리지 않고 `Faulted` 상태로 만든 사건의 번호로 예외를 던집니다.
- 다른 스레드의 `stop()`·`disconnect()`가 `run()`·`home()`의 대기를 끊으면 E203을 던집니다.
- 같은 함수를 다시 호출하면 직전 호출을 이어 가지 않고, **그 시점의 lifecycle과 actuator 상태로 처음부터
  확인합니다.**

> [!TIP]
> 이 장의 내용은 다음 예제로 확인할 수 있습니다.
>
> - [`03_lifecycle_walkthrough.cpp`](../../cpp/examples/03_lifecycle_walkthrough.cpp): 숫자 키로
>   전이 함수를 선택해 호출합니다. 어느 lifecycle에서든 모든 함수를 호출할 수 있어 거부되는 경우도
>   확인할 수 있고, 상태 줄이 계속 갱신되므로 CAN cable을 분리하면 `Faulted`로 전이하는 과정이
>   나타납니다.

## 3. Homing

homing은 각 finger를 hard stop까지 밀어 hard stop 지점을 원점으로 삼는 절차입니다. homing이
완료되기 전에는 절대 기준 위치가 존재하지 않습니다. 그래서
[`homing_state`](07_cpp_api_reference/types_state.md#enum-homingstate)가 `Succeeded`가 되기 전까지는
[`Idle`](07_cpp_api_reference/types_command.md#idle)을 뺀 모든 [`set_command()`](07_cpp_api_reference/hand.md#handset_command)가 E205 예외로 거부됩니다.

[`home()`](07_cpp_api_reference/hand.md#handhome)은 완료까지 대기하고, 실패하면 예외를 던집니다. 다음은 예외를 처리하는 예입니다.

```cpp
try {
  hand.home();
} catch (const ah2::Exception& error) {
  // E504이면 메시지의 단계와 actuator 번호를 확인합니다
}
```

- `Running`이 아닌 상태에서 호출하면 homing이 actuator를 enable하고, enable이 확인된 시점에
  `Running` 상태가 됩니다. 그래서 [`run()`](07_cpp_api_reference/hand.md#handrun)을 먼저 호출할 필요가 없습니다.
- 시작할 때 `run()`과 같은 검사를 하고, `disabled_actuators` 필드에 넣지 않은 actuator가 모두 enable되어야
  진행합니다.
- `auto_home=true`이면 `run()`이 homing을 자동으로 진행합니다. `homing_state` 값이 `Succeeded`가
  아니면 `Running` 상태에서 호출한 `run()`도 homing을 시작하므로, finger가 hard stop까지 이동합니다.
- 성공하면 모든 actuator가 encoder count `1000`을 유지하는 명령이 적용됩니다.
- 실패하면 `homing_state` 필드가 `Failed`가 되고 E504 예외를 던집니다. 메시지에 실패한 단계와 actuator
  번호가 들어 있고, 실패한 actuator의 `issue` 필드(SDK가 actuator마다 기록하는 문제)에도
  기록됩니다([6.8.1 Actuator 오류](#81-actuator-오류)).
- [`connect()`](07_cpp_api_reference/hand.md#handconnect)와 `Faulted` 상태에서의
  [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault)는 새로 연결하므로 `homing_state` 값을 `NotRun`으로
  되돌립니다. 이때는 homing을 다시 진행해야 합니다.

> [!WARNING]
> finger가 완전히 펴지지 못하게 막혀 있으면 SDK가 막힌 지점을 hard stop으로 인식해, 원점이
> 어긋난 채 `homing_state` 값이 `Succeeded`가 됩니다. homing 전에 주변을 비우고 완료까지 접촉하지 마십시오.
> 완료는 `homing_state` 값이 `Succeeded`인지 또는 log의 `homing complete`로 확인하십시오.

> [!TIP]
> 이 장의 내용은 다음 예제로 확인할 수 있습니다.
>
> - [`04_homing.cpp`](../../cpp/examples/04_homing.cpp): homing 전에 joint 명령을 전송해
>   E205 예외로 거부되는 것을 확인하고, homing 뒤에 같은 명령이 적용되는 것을
>   확인합니다. encoder count를 homing 전후로 함께 출력합니다.

## 4. 제어 설정

제어 설정은 max effort와 controller 설정 두 가지이며, 명령이 actuator 전송값으로 변환되는
방식을 결정합니다. SDK가 매 cycle 전송하는 값은 actuator마다 position(encoder count)과
effort(정격 전류의 0.1%, 부호가 방향) 둘 중 하나입니다. 정격 전류는 모든 actuator가 400 mA이므로
`1000`(100%)이 400 mA입니다.

두 설정은 lifecycle과 무관하게 언제든 호출할 수 있고
[`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect)와 [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault)를 지나도 유지됩니다.

### 4.1 Max effort

max effort는 actuator로 전송되는 effort의 상한입니다. 단위는 정격 전류의 0.1%이고 기본값은
`1000`입니다. `[0, 2000]` 밖의 값을 전달하면 해당 범위로 제한하여 적용합니다. NaN이나 Inf를 전달하면 E105
예외를 던집니다.

상한은 [`set_max_effort()`](07_cpp_api_reference/hand.md#handset_max_effort)로 설정합니다. actuator
전체에 같은 값을 적용하려면 `double` 하나를 전달합니다.

```cpp
hand.set_max_effort(1000.0);
```

actuator마다 다르게 적용하려면 `actuator_count`개의 값을 담은 `std::vector<double>`을 전달합니다. 길이가
다르면 `set_max_effort()`는 E109 예외를 던지고 기존 값을 유지합니다. 다음은 thumb actuator에 `1000`, 나머지 actuator에 `800`을
적용하는 예입니다.

```cpp
const ah2::HandDescription& description = hand.get_description();

std::vector<double> max_effort(description.actuator_count, 800.0);
for (std::size_t a = 0; a < description.actuator_count; ++a) {
  if (description.actuator_finger[a] == ah2::Finger::Thumb) max_effort[a] = 1000.0;
}
hand.set_max_effort(max_effort);
```

적용 중인 값은 [`get_max_effort()`](07_cpp_api_reference/hand.md#handget_max_effort)로 확인합니다.
`get_max_effort()`는 actuator 순서로 `actuator_count`개의 값을 반환합니다.

### 4.2 Controller

controller는 명령을 actuator에 전송할 값으로 변환합니다. 변환에 사용하는 filter와 gain은 controller마다
[`JointPositionConfig`](07_cpp_api_reference/types_config.md#jointpositionconfig)와
[`JointImpedanceConfig`](07_cpp_api_reference/types_config.md#jointimpedanceconfig)에 있고,
[`set_controller_config()`](07_cpp_api_reference/hand.md#handset_controller_config)에 둘 중 하나를 전달합니다.
전달하지 않은 controller의 설정은 바뀌지 않습니다. 호출 시점에는 제약이 없고 다음 cycle부터 반영됩니다. 한 번도
호출하지 않으면 각 필드의 기본값이 적용됩니다.

값이 non-finite이거나 허용 범위 밖이거나 배열의 길이가 다르면 `set_controller_config()`가 E106~E109 예외를
던지고 기존 설정을 유지합니다. 허용 범위는 각 controller 절에 있습니다.

#### 4.2.1 Joint position controller

joint position controller는 joint 각도 명령을 actuator position으로 변환합니다. 입력에는 deadband와
low-pass filter가 적용되어 잡음과 불연속한 변화를 거릅니다.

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

`cutoff_freq`·`deadband` 값이 non-finite이거나 음수면 E106 예외를 던집니다. `cutoff_freq` 값은 입력이 실제로
갱신되는 주기에 맞춥니다. 낮추면 지연이 커지고 높이면 filter 효과가 줄어듭니다. 적용 중인 값은
[`get_joint_position_config()`](07_cpp_api_reference/hand.md#handget_joint_position_config)로 확인합니다.

#### 4.2.2 Joint impedance controller

joint impedance controller는 joint 각도 명령을 actuator effort로 변환합니다. effort가 목표와의
변위에 비례하므로 finger가 외력에 밀리게 두거나 파지력을 제어할 때 사용합니다. `stiffness` 값은
joint별 0~1이고 damping은 SDK가 정합니다.

`JointImpedanceConfig`는 [`HandDescription`](07_cpp_api_reference/types_description.md#handdescription)으로
만듭니다. `JointImpedanceConfig(description)`은 model의 기본값이고,
[`get_joint_impedance_config()`](07_cpp_api_reference/hand.md#handget_joint_impedance_config)는 적용 중인 값을
반환합니다. `stiffness` 필드는 active joint 순서이므로, joint 이름으로 고를 때는 `active_joints` 필드로 joint
인덱스를 거칩니다.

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

`stiffness` 필드의 길이가 `active_joint_count`가 아니면 E109, 값이 non-finite이거나 0~1 밖이면 E107,
`cutoff_freq` 값이 non-finite이거나 음수면 E108 예외를 던집니다. 적용 중인 값은 `get_joint_impedance_config()`로
확인합니다.

> [!TIP]
> 이 장의 내용은 다음 예제로 확인할 수 있습니다. controller마다 파일이 하나씩입니다.
>
> - [`05_max_effort.cpp`](../../cpp/examples/05_max_effort.cpp): 같은 명령을 유지한 채 상한만
>   세 번 높이며 측정 전류가 함께 증가하는 것을 출력합니다. `[0, 2000]` 밖의 값이 예외 없이
>   제한되는 것도 확인합니다.
> - [`06_position_controller.cpp`](../../cpp/examples/06_position_controller.cpp): 같은 계단 입력을
>   filter를 끈 상태와 차단 주파수가 다른 두 상태에서 각각 전송해 로봇 핸드로 보내는 값을 나란히 출력하고,
>   `deadband` 값보다 작은 변화가 무시되는 것을 확인합니다.
> - [`07_impedance_controller.cpp`](../../cpp/examples/07_impedance_controller.cpp): 같은 target을
>   유지한 채 인덱스 j2의 `stiffness` 값만 0.2·0.5·1로 높이며 로봇 핸드로 보내는 effort가 증가하는 것을
>   출력합니다. finger를 붙잡아 변위를 만들면 값이 달라집니다.

## 5. 명령

### 5.1 명령 타입

명령은 5종류의 struct로 구분되며, [`set_command()`](07_cpp_api_reference/hand.md#handset_command)에
하나를 전달하여 전송합니다. `Idle`은 빈 struct이고, 나머지 4개는 필드가 `target` 하나뿐입니다.
전송한 명령이 유지되는 기간은 [6.5.3 명령 유지](#53-명령-유지)에 있습니다.

| 명령 구조체 | `target` 필드 | 입력 | Controller | Actuator로 보내는 값 |
|---|---|---|---|---|
| [`Idle`](07_cpp_api_reference/types_command.md#idle) | 없음 | 없음 | 없음 | actuator effort `0` |
| [`JointPositionCommand`](07_cpp_api_reference/types_command.md#jointpositioncommand) | `std::vector<double>`, `active_joint_count`개 | joint position [rad] | joint position | actuator position |
| [`JointImpedanceCommand`](07_cpp_api_reference/types_command.md#jointimpedancecommand) | `std::vector<double>`, `active_joint_count`개 | joint position [rad] | joint impedance | actuator effort |
| [`ActuatorPositionCommand`](07_cpp_api_reference/types_command.md#actuatorpositioncommand) | `std::vector<double>`, `actuator_count`개 | actuator position [encoder count] | 없음 | actuator position |
| [`ActuatorEffortCommand`](07_cpp_api_reference/types_command.md#actuatoreffortcommand) | `std::vector<double>`, `actuator_count`개 | actuator effort [정격 전류의 0.1%] | 없음 | actuator effort |

`target` 필드가 있는 명령 4개는 [`HandDescription`](07_cpp_api_reference/types_description.md#handdescription)으로
만들고, 기본 생성자가 없습니다. 생성자가 `target` 필드를 위 표의 길이만큼 `0`으로 채웁니다. Gen2와 Gen2B는 두
길이가 모두 16이고, thumb 4개 뒤에 나머지 finger가 3개씩 배치됩니다. 인덱스마다의 이름과 순서는
[1.2 Joint와 actuator](01_specification.md#2-joint와-actuator)에 있습니다.

다음은 명령마다 값을 채워 전송하는 예입니다. `description`은 `hand.get_description()`이 반환한
`HandDescription`이고, joint 명령의 `target` 값은 Gen2·Gen2B의 active joint 순서로 쓴 자세입니다.

`Idle`은 `target` 필드를 갖지 않습니다. actuator를 활성 상태로 유지한 채 effort를 `0`으로 전송하므로
joint를 외력으로 움직이면 저항이 발생하며, 토크를 완전히 제거하려면
[`stop()`](07_cpp_api_reference/hand.md#handstop)을 사용하십시오. 다음은 빈 struct를 전달하는 예입니다.

```cpp
ah2::Idle idle;
hand.set_command(idle);
```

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

`JointImpedanceCommand`의 `target`도 rad 단위입니다. 동일한 `target`을 `JointPositionCommand` 대신
`JointImpedanceCommand`로 전달하면 actuator position이 아니라 actuator effort가 전송됩니다.

```cpp
ah2::JointImpedanceCommand joint_impedance(description);
joint_impedance.target = {
    0.20,  0.35,  0.10, 0.25,   // thumb   j0 j1 j2 j3
    0.08,  0.45,  0.30,         // index   j1 j2 j3
    0.04,  0.55,  0.40,         // middle
   -0.04,  0.65,  0.50,         // ring
   -0.08,  0.75,  0.60};        // baby
hand.set_command(joint_impedance);
```

`ActuatorPositionCommand`의 `target`은 encoder count 단위이고 controller를 거치지 않습니다. 다음 값은
`JointPositionCommand`에 지정한 `target`을 Gen2에서
[`ik_joint_to_actuator()`](07_cpp_api_reference/hand_kinematics.md#ik_joint_to_actuator)로 변환한
결과이므로 동일한 자세에 해당합니다. Gen2B는 kinematics가 달라 결과가 다릅니다.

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

`ActuatorEffortCommand`의 `target`은 정격 전류의 0.1% 단위입니다. 부호가 방향을 나타내며 ±`max_effort` 값으로
제한된 뒤 전송됩니다. 다음은 모든 actuator에 30%에 해당하는 `300`을 전송하는 예입니다.

```cpp
ah2::ActuatorEffortCommand actuator_effort(description);
actuator_effort.target.assign(description.actuator_count, 300.0);
hand.set_command(actuator_effort);
```

동일한 인덱스의 joint와 actuator는 서로 대응하지 않습니다. 두 공간의 변환은
[6.6 Kinematics](#6-kinematics)에 있습니다.

### 5.2 검사와 clamp

`set_command()`는 `target` 필드의 길이를 검사하고, 상태를 검사하고, 값을 검사하고, 위치 명령이면 `target`을
조정한 뒤 명령을 적용합니다. 앞의 세 검사는 명령을 거부하며, 마지막 단계는 값을 수정하여 통과시킵니다.

`target` 필드의 길이가 그 hand의 `HandDescription`과 다르면 `set_command()`는 lifecycle과 관계없이 E109 예외를
던지고 직전 명령을 유지합니다. 이때 `rejected_command_count` 값은 늘지 않습니다.

```text
[right] [E109] cannot set command: target has 21 values, expected 16
```

#### 5.2.1 상태에 따른 거부

명령은 `lifecycle` 필드가 `Running`이고 `homing_state` 필드가 `Succeeded`일 때 적용됩니다. 조건을 만족하지 않으면
명령이 적용되지 않고 예외를 던집니다.

| 상태 | 예외 |
|---|---|
| `lifecycle`이 `Disconnected` | E202 |
| `lifecycle`이 `Connected`. `run()`이 enable을 확인하기 전 포함 | E204 |
| `lifecycle`이 `Running`이고 `homing_state`가 `Succeeded`가 아님 | E205. `Idle`은 통과 |
| `lifecycle`이 `Faulted` | `Faulted`로 만든 사건의 번호 |

#### 5.2.2 값에 따른 거부

값 검사를 통과하지 못한 명령은 적용되지 않고 **직전 명령이 그대로 계속 전송됩니다.**
다음 두 조건 중 하나에 해당하는 경우입니다.

- `target`에 NaN이나 Inf가 있는 경우
- `ActuatorPositionCommand`의 `target`이 `int32` 범위를 벗어난 경우

값 검사 실패는 예외를 던지지 않습니다. [`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics)의
`rejected_command_count` 값이 1 늘어나고 warning log가 남습니다. log는 잘못된 값이 이어지는 동안 한 번만 남고,
정상 값이 전달된 뒤 다시 잘못되면 새로 남습니다.

`target`을 계산한 직후 애플리케이션이 finite 여부를 검사하기를 권장합니다.

#### 5.2.3 동작 범위 clamp

값 검사를 통과한 joint 명령은 `target`이 finger별 동작 범위로 투영된 뒤 적용됩니다. 전송 전에
투영 결과를 확인할 필요가 있을 때만
[`clamp(const HandDescription&)`](07_cpp_api_reference/types_command.md#jointpositioncommandclamp)를 직접 호출합니다.
`clamp(const HandDescription&)`는 인자로 받은 `HandDescription`의 model 범위로 `target` 필드를 투영하고, 길이가
다르면 E109 예외를 던집니다.

```cpp
command.clamp(hand.get_description());   // 투영만 미리 확인합니다
```

범위 모델은 [Joint 동작 범위](12_workspace_limits.md)에 있습니다.

`ActuatorPositionCommand`는 투영하지 않습니다. 다만 `1000`보다 작은 `target`은 `1000`으로 올려서 보내므로,
actuator가 homing에서 원점으로 삼은 hard stop까지 밀리지 않습니다.

> [!IMPORTANT]
> clamp는 동작 범위만 검사합니다. self-collision, 주변 물체, cable, payload는 검사하지 않습니다.
> 충돌·속도·힘 제한은 애플리케이션이 따로 걸어야 합니다.

### 5.3 명령 유지

명령은 다음 `set_command()`까지 유지되지만, `Running` 상태를 벗어나면 무효가 됩니다.
[`stop()`](07_cpp_api_reference/hand.md#handstop)·[`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect)·`Faulted` 상태에서의
[`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault)와 실패한 `run()`·`home()`은 명령을 `Idle`로 지웁니다.
다시 `Running` 상태가 될 때는 아래 표의 명령에서 시작하므로, 필요한 자세는 `Running` 상태로 복귀한 뒤 다시
전송해야 합니다.

| `Running`으로 들어가는 경로 | 처음 적용되는 명령 |
|---|---|
| [`run()`](07_cpp_api_reference/hand.md#handrun) | enable한 순간의 측정 위치를 유지하는 `ActuatorPositionCommand` |
| homing 성공 | 모든 actuator가 encoder count `1000`을 유지하는 `ActuatorPositionCommand` |

두 명령은 자세가 갑자기 무너지지 않도록 SDK가 채우는 명령입니다. 이 명령이 적용되는 동안
`commanded.source` 필드는 `Internal`이고([6.7.4.1 제어 주체](#741-제어-주체source)), `set_command()`를 호출하면 그
명령으로 바뀝니다.

> [!TIP]
> 이 장의 내용은 다음 예제로 확인할 수 있습니다. 명령 종류마다 파일이 하나씩입니다.
>
> - [`08_idle.cpp`](../../cpp/examples/08_idle.cpp): `Idle`과 `stop()`을 차례로 실행해 측정 전류와
>   속도의 차이를 출력하고, `Running` 상태를 벗어났다 복귀할 때 어느 명령에서 시작하는지 확인합니다.
> - [`09_joint_position.cpp`](../../cpp/examples/09_joint_position.cpp): 정상 `target`, 동작 범위를
>   벗어난 `target`, NaN이 섞인 `target`을 차례로 전송해 세 검사 중 예외를 던지는 것이 하나뿐임을
>   확인합니다.
> - [`10_joint_impedance.cpp`](../../cpp/examples/10_joint_impedance.cpp): 같은 16개 값을 두 명령
>   struct에 각각 대입해 전송하고, `setpoint_mode`·`setpoint` 필드가 달라지는 것을 출력합니다.
> - [`11_actuator_position.cpp`](../../cpp/examples/11_actuator_position.cpp): 측정 count에 offset을
>   더해 `target`을 만들고, `target`이 첫 cycle부터 로봇 핸드로 보내는 값에 그대로 반영되는 것과 `int32` 범위 검사를
>   확인합니다.
> - [`12_actuator_effort.cpp`](../../cpp/examples/12_actuator_effort.cpp): 부호를 바꾸며 방향이
>   바뀌는 것을 출력하고, 상한보다 큰 값을 전송해 어느 값이 적용되는지 확인합니다.

## 6. Kinematics

kinematics 함수는 joint 공간과 actuator 공간을 변환하는 free function입니다. [`Hand`](07_cpp_api_reference/hand.md#hand) 없이도 호출할 수
있어, 명령을 전송하기 전에 target을 확인하거나 기록한 encoder 값을 나중에 joint 각도로 변환할
때 사용합니다.

### 6.1 변환 함수

변환 함수는 forward kinematics와 inverse kinematics 두 개이며, 입력과 출력의 단위가 서로
반대입니다. 두 함수 모두 첫 인자로 `HandConfig`에 넣은 것과 같은 hand model을 받고, 입력과 출력의 길이는 그
model의 [`HandDescription`](07_cpp_api_reference/types_description.md#handdescription)을 따릅니다.

| 함수 | 입력 | 출력 |
|---|---|---|
| [`fk_actuator_to_joint()`](07_cpp_api_reference/hand_kinematics.md#fk_actuator_to_joint) | `HandModel`, `std::vector<int>` encoder count, `actuator_count`개 | `std::vector<double>` rad, `joint_count`개 |
| [`ik_joint_to_actuator()`](07_cpp_api_reference/hand_kinematics.md#ik_joint_to_actuator) | `HandModel`, `std::vector<double>` rad, `active_joint_count`개 | `std::vector<int>` encoder count, `actuator_count`개 |

다음은 target을 actuator position으로 변환한 뒤 다시 joint 각도로 되돌리는 예입니다. 두 함수는 결과를 새
`std::vector`로 반환합니다.

```cpp
const std::vector<int>    encoder = ah2::ik_joint_to_actuator(config.hand_model, command.target);
const std::vector<double> joints  = ah2::fk_actuator_to_joint(config.hand_model, encoder);
```

매 cycle 변환할 때는 출력 인자를 받는 overload를 씁니다. 출력 vector의 길이가 이미 맞으면 저장 공간을 다시
쓰므로, 두 번째 호출부터는 할당하지 않습니다.

```cpp
std::vector<int>    encoder;   // 루프 밖에서 한 번 만듭니다
std::vector<double> joints;

// 매 cycle
ah2::ik_joint_to_actuator(config.hand_model, command.target, encoder);
ah2::fk_actuator_to_joint(config.hand_model, encoder, joints);
```

입력의 길이가 다르면 두 함수 모두 E109 예외를 던지고 출력 인자를 바꾸지 않습니다. `hand_model` 인자에
`HandModel`에 정의되지 않은 값을 넘기면 E103 예외를 던집니다.

```text
[E109] cannot compute kinematics: encoder has 15 values, expected 16
```

`get_state().joints.position_rad` 필드는 SDK가 `fk_actuator_to_joint()`로 채운 값입니다. 같은 encoder
값을 직접 전달하면 같은 결과를 얻습니다.

### 6.2 Active joint와 passive joint

active joint는 명령으로 각도를 지정하는 joint이고, passive joint는 지정 대상이 아닌 joint입니다.
inverse kinematics 입력은 active joint `active_joint_count`개이고 forward kinematics 출력은 passive를 포함한
`joint_count`개이므로, 두 함수는 입력과 출력의 길이가 다릅니다. Gen2와 Gen2B는 16개와 21개입니다.

`HandDescription`의 `active_joints` 필드는 active joint마다 joint 인덱스를 담습니다. 다음은 forward kinematics
결과에서 active joint를 골라 명령을 만드는 예입니다.

```cpp
const ah2::HandDescription& description = ah2::get_description(config.hand_model);
const std::vector<double> joints = ah2::fk_actuator_to_joint(config.hand_model, encoder);

ah2::JointPositionCommand command(description);
for (std::size_t j = 0; j < description.active_joint_count; ++j) {
  command.target[j] = joints[description.active_joints[j]];
}
```

passive joint의 인덱스는 `passive_joints` 필드에, 인덱스마다의 이름은 `joint_names` 필드에 있습니다.

> [!IMPORTANT]
> forward kinematics 결과를 명령의 `target` 필드에 그대로 대입하면 길이가 달라 `set_command()`가 E109 예외를
> 던집니다. 앞의 `active_joint_count`개만 잘라 넣으면 거부되지는 않지만, thumb 뒤의 finger부터 joint가 어긋나
> 의도한 자세와 다른 명령이 전송됩니다. 위 예처럼 `active_joints` 필드로 골라 넣으십시오.

> [!TIP]
> 이 장의 내용은 다음 예제로 확인할 수 있습니다.
>
> - [`13_kinematics.cpp`](../../cpp/examples/13_kinematics.cpp): target을 actuator로 변환한 뒤 다시
>   joint로 되돌려 왕복 오차를 출력합니다. 같은 비교를 앞 16개 항목으로 수행한 결과도 함께 출력하므로
>   두 인덱스 공간의 차이가 수치로 나타납니다. 변환 부분은 로봇 핸드 없이도 실행됩니다.

## 7. HandState

[`HandState`](07_cpp_api_reference/types_state.md#handstate)는 로봇 핸드에서 읽은 값을 한 구조체에 모은 것이며, [`get_state()`](07_cpp_api_reference/hand.md#handget_state)가 반환합니다.
호출은 다음 한 줄입니다.

```cpp
const ah2::HandState state = hand.get_state();
```

값을 반환하는 `get_state()`는 호출할 때마다 배열을 새로 할당합니다. 매 cycle 읽는 루프에서는 `HandState`
구조체를 [`HandDescription`](07_cpp_api_reference/types_description.md#handdescription)으로 한 번 만들어 두고,
출력 인자를 받는 `get_state()`로 채우십시오. 길이가 이미 맞으면 원소만 복사하고 할당하지 않습니다. 기본
생성했거나 다른 model의 길이로 만든 `HandState` 구조체는 첫 호출에서 길이를 맞춥니다.

```cpp
ah2::HandState state(hand.get_description());   // 루프 밖에서 한 번 만듭니다

// 매 cycle
hand.get_state(state);
```

| 필드 | 타입 | 설명 |
|---|---|---|
| `timestamp` | `std::int64_t` | 그 cycle의 시각 |
| `actuators` | [`ActuatorState`](07_cpp_api_reference/types_state.md#actuatorstate) | actuator마다 위치·속도·전류 |
| `joints` | [`JointState`](07_cpp_api_reference/types_state.md#jointstate) | joint마다 각도·속도·추정 토크 |
| `tactile` | [`TactileState`](07_cpp_api_reference/types_state.md#tactilestate) | 촉각 센서 값 |
| `commanded` | [`CommandedState`](07_cpp_api_reference/types_state.md#commandedstate) | 이번 cycle의 명령과 actuator에 보낸 값 |

`timestamp` 필드는 `CLOCK_REALTIME` 기준 epoch ns이며, `0`이면 아직 값이 없다는 뜻입니다. rosbag과
시각을 맞추는 용도이고, 주기 측정에는 [`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics)의
`loop_health.period_ms` 필드를 사용하십시오. snapshot이 얼마나 지난 값인지 판단하려면 `get_state()`를 호출한
monotonic 시각을 애플리케이션이 함께 기록하십시오.

`get_state()`와 [`get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics)는 각각 최신
버퍼를 개별적으로 읽습니다. 두 호출 사이에 cycle이 하나 경과할 수 있으므로, 양쪽 값을 비교할
때는 한 번 읽은 결과를 재사용하십시오. `Faulted` 상태에서는 `get_state()`의 값이 제어·통신 루프가 멈춘 때의 값으로
고정됩니다. `get_diagnostics()`도 같지만, 호출한 순간의 값을 담는 필드가 있습니다([6.8 Diagnostics](#8-diagnostics)).

### 7.1 ActuatorState

`actuators` 필드는 actuator별 측정값입니다. 각 배열은 `actuator_count`개이고 `actuator_names` 필드의 순서를
따릅니다. Gen2·Gen2B의 배열 순서는 [1.2.3 Actuator](01_specification.md#23-actuator)에 있습니다.

| 필드 | 타입 | 단위 |
|---|---|---|
| `actuators.position_count` | `std::vector<std::int32_t>` | encoder count |
| `actuators.velocity_rpm` | `std::vector<std::int32_t>` | rpm |
| `actuators.current_mA` | `std::vector<std::int16_t>` | mA |

### 7.2 JointState

`joints` 필드는 actuator 값을 kinematics로 joint 공간에 옮긴 값이며, 각 배열은 passive joint를 포함해
`joint_count`개(Gen2·Gen2B는 21개)이고 `joint_names` 필드의 순서를 따릅니다. joint 위치 그림과 배열 순서는
[1.2 Joint와 actuator](01_specification.md#2-joint와-actuator)에, 두 공간의 변환은 [6.6 Kinematics](#6-kinematics)에
있습니다.

| 필드 | 타입 | 단위 |
|---|---|---|
| `joints.position_rad` | `std::vector<double>` | rad |
| `joints.velocity_rad_s` | `std::vector<double>` | rad/s |
| `joints.effort_Nm` | `std::vector<double>` | N·m |

> [!IMPORTANT]
> `joints.effort_Nm` 필드는 actuator 전류에서 모터 토크 상수를 고려하여 추정한 joint 토크입니다. 구동부의
> 손실과 마찰은 반영하지 않으며, passive joint인 joint4에서는 NaN입니다.

### 7.3 TactileState

`state.tactile` 필드는 finger와 palm의 taxel 값입니다. 센서가 전송한 raw 값을
`std::int32_t`에 그대로 담은 값이라 단위도 정규화도 없습니다. tactile bias를 설정하면 raw 값 대신
bias와의 차이를 담습니다.

값은 영역별로 읽습니다. 영역은 [`TactileArea`](07_cpp_api_reference/types_description.md#enum-tactilearea) 값
(`Thumb`·`Index`·`Middle`·`Ring`·`Baby`·`Palm`)으로 고르고, 그 hand가 가진 영역은 `HandDescription`의
`tactile_areas` 필드에 있습니다. 다음은 그 hand의 모든 영역을 영역 이름과 함께 출력하는 예입니다.

```cpp
const ah2::HandDescription& description = hand.get_description();
const ah2::HandState state = hand.get_state();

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

Gen2와 Gen2B는 finger 영역마다 taxel이 17개, `Palm` 영역에 58개이고 모두 143개(`taxel_count`)입니다. taxel 번호
그림과 영역 안 인덱스의 대응은 [1.3 Tactile 센서](01_specification.md#3-tactile-센서)에 있습니다.

`state.tactile[area]`는 그 영역의 읽기 전용 view인 [`Taxels`](07_cpp_api_reference/types_state.md#taxels)를
반환하고, view는 `size()`·`[]`·범위 for문으로 읽습니다.

| 읽는 대상 | 결과 |
|---|---|
| hand가 가진 영역 | 그 영역의 taxel 수만큼의 view |
| hand가 갖지 않은 영역 | 빈 view. `size()`가 `0`이고 범위 for문은 한 번도 실행되지 않음 |
| 영역의 taxel 수 이상인 인덱스 | E110 예외 |

```text
[E110] cannot read tactile: Index has 17 taxels, asked for 17
```

영역 구분 없이 모든 taxel을 한 번씩 읽을 때는 `for (std::int32_t value : state.tactile)`처럼 `state.tactile`
필드를 범위 for문에 넣습니다. `tactile_areas` 순서로 `taxel_count`개를 읽습니다.

view는 `HandState` 구조체의 버퍼를 가리키므로 그 구조체가 남아 있는 동안 유효하고, 그 구조체에 다른 값을
대입하거나 이동하거나 `get_state(state)`가 길이를 다시 맞추면 무효가 됩니다. 같은 이유로
`hand.get_state().tactile[ah2::TactileArea::Index][7]`처럼 임시 `HandState` 구조체에서 tactile 영역을 고르는 코드는
컴파일되지 않으므로, `HandState` 구조체를 변수에 받은 뒤 읽으십시오.

한 `HandState` 구조체 안에서도 tactile 영역끼리는 최대 tactile 프레임의 한 주기만큼 시점이 다를 수 있습니다. tactile
프레임이 프레임마다 따로 도착하기 때문이며, `HandState` 구조체의 시각은 `timestamp` 필드 하나입니다.

접촉 판정 임계값은 SDK가 기준을 제시하지 않습니다. 접촉이 없는 상태의 값을 tactile bias로 설정하고
bias와의 차이를 확인하십시오.

```cpp
// 아무것도 로봇 핸드에 닿지 않은 상태에서 호출합니다
hand.set_tactile_bias();

// 다음 cycle부터 적용되므로 한 cycle 뒤에 읽습니다
std::this_thread::sleep_for(std::chrono::milliseconds(10));
const ah2::HandState state = hand.get_state();            // tactile 필드는 bias와의 차이
const ah2::TactileState bias = hand.get_tactile_bias();   // 빼고 있는 값
```

| 호출 | 결과 |
|---|---|
| [`set_tactile_bias()`](07_cpp_api_reference/hand.md#handset_tactile_bias) | 요청만 하고 바로 반환합니다. 다음 cycle의 raw 값이 bias가 됩니다 |
| [`reset_tactile_bias()`](07_cpp_api_reference/hand.md#handreset_tactile_bias) | 요청만 하고 바로 반환합니다. 다음 cycle부터 bias가 `0`입니다 |
| [`get_tactile_bias()`](07_cpp_api_reference/hand.md#handget_tactile_bias) | 지금 빼고 있는 값을 반환합니다. 설정하지 않았으면 모두 `0`입니다 |

bias가 적용된 cycle부터 `state.tactile` 필드는 taxel마다 raw 값에서 bias를 뺀 값이며, 이 값은
음수일 수 있습니다. bias가 적용되면 log에 `tactile bias set` 줄이 남습니다. bias는
`reset_tactile_bias()`를 호출할 때까지 유지되고 `clear_fault()`와 `disconnect()` 뒤에도 남습니다.

`set_tactile_bias()`·`reset_tactile_bias()`는 `Connected`·`Running` 상태에서 호출할 수 있고 토크가 필요하지 않습니다.
`Disconnected` 상태에서는 E202로, `Faulted` 상태에서는 `Faulted` 상태로 만든 사건의 번호로 거부됩니다.

> [!NOTE]
> bias는 한 cycle의 값이라 그 순간의 noise가 함께 들어갑니다. 온도와 오래 쥐고 있던 상태도 값을
> 바꾸므로, 오래 실행하는 애플리케이션은 접촉이 없을 때 `set_tactile_bias()`를 다시 호출하십시오.

### 7.4 CommandedState

`commanded` 필드는 마지막으로 받은 명령과, 이번 cycle에 그 명령을 변환해 actuator에 보낸 값을 담습니다.

| 필드 | 타입 | 설명 |
|---|---|---|
| `commanded.command_mode` | [`CommandMode`](07_cpp_api_reference/types_command.md#enum-commandmode) | 마지막으로 받은 명령의 종류 |
| `commanded.target` | `std::vector<double>` | 마지막으로 받은 명령의 `target`. 길이는 joint 명령이면 `active_joint_count`, actuator 명령이면 `actuator_count`, `Idle`이면 `0` |
| `commanded.setpoint_mode` | [`SetpointMode`](07_cpp_api_reference/types_state.md#enum-setpointmode) | `setpoint` 값의 종류 |
| `commanded.setpoint` | `std::vector<double>` | 명령을 변환해 actuator에 보낸 값(actuator 위치나 effort). 길이 `actuator_count` |
| `commanded.source` | [`CommandSource`](07_cpp_api_reference/types_state.md#enum-commandsource) | 이번 cycle의 제어 주체 |

#### 7.4.1 제어 주체(`source`)

`source` 필드는 이번 cycle에 무엇이 actuator를 제어했는지 나타냅니다. 표의 명령 적용 열은 `set_command()`로 받은
명령이 그 cycle에 적용됐는지입니다.

| `source` | 명령 적용 | 상황 |
|---|---|---|
| `Command` | 적용 | `Running`, homing 완료, `set_command()`로 명령을 받음 |
| `Internal` | 안 됨 | quick stop 확인 중, homing 중이나 homing 전, `run()`·homing 뒤 SDK의 위치 유지([6.5.3 명령 유지](#53-명령-유지)) |
| `None` | 안 됨 | `Connected`·`Faulted`. `clear_fault()`의 오류 해제 중 포함 |

`source` 값이 `Command`가 아닌 cycle에는 `command_mode` 필드가 명령의 종류를 유지하고, `setpoint_mode` 필드는
`None`이며, `target`·`setpoint` 필드는 모두 NaN입니다.

#### 7.4.2 명령과 actuator에 보낸 값(`target`·`setpoint`)

명령이 적용된 cycle(`source` 값이 `Command`)에는 명령의 종류에 따라 다음 값이 담깁니다.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/command/command_flow_dark.svg">
  <img src="../assets/command/command_flow.svg" alt="명령 종류별로 거치는 controller와 actuator에 보내는 값">
</picture>

| 보낸 명령 | `command_mode` | `target` | `setpoint_mode` | `setpoint` |
|---|---|---|---|---|
| [`JointPositionCommand`](07_cpp_api_reference/types_command.md#jointpositioncommand) | `JointPosition` | 동작 범위 안으로 투영한 active joint 각도[rad] | `ActuatorPosition` | actuator 위치[encoder count] |
| [`JointImpedanceCommand`](07_cpp_api_reference/types_command.md#jointimpedancecommand) | `JointImpedance` | 동작 범위 안으로 투영한 active joint 각도[rad] | `ActuatorEffort` | actuator effort[정격 전류의 0.1%] |
| [`ActuatorPositionCommand`](07_cpp_api_reference/types_command.md#actuatorpositioncommand) | `ActuatorPosition` | actuator 위치[encoder count] | `ActuatorPosition` | actuator 위치[encoder count] |
| [`ActuatorEffortCommand`](07_cpp_api_reference/types_command.md#actuatoreffortcommand) | `ActuatorEffort` | actuator effort[정격 전류의 0.1%] | `ActuatorEffort` | actuator effort[정격 전류의 0.1%] |
| [`Idle`](07_cpp_api_reference/types_command.md#idle) | `Idle` | 비어 있음 | `ActuatorEffort` | 모두 `0` |

- `target` 필드는 joint 명령이면 active joint 순서이고, 그 밖에는 actuator 순서입니다.
  `setpoint` 필드는 actuator 순서입니다.
- joint 명령은 finger별 [동작 범위](12_workspace_limits.md) 안으로 투영됩니다.
- 오류를 보고하거나 enable되지 않은 actuator의 `setpoint`는 측정 위치나 effort `0`입니다([6.8.1 Actuator 오류](#81-actuator-오류)).
- 정격 전류는 400 mA이고, effort `1000`이 100%입니다.
- 명령이 로봇 핸드로 보내는 값으로 바뀌는 과정은 [6.5.1 명령 타입](#51-명령-타입)에 있습니다.

다음은 로봇 핸드로 보낸 actuator 위치를 읽어 측정 위치와의 오차를 계산하는 예입니다.

```cpp
if (state.commanded.setpoint_mode == ah2::SetpointMode::ActuatorPosition) {
  const double error = state.commanded.setpoint[0] - state.actuators.position_count[0];
}
```

추종을 확인할 때는 같은 공간끼리 비교하십시오. `setpoint_mode`가 `ActuatorPosition`일 때의
`setpoint` 필드와 `state.actuators.position_count` 필드가 짝입니다. rad 단위인 joint 명령의
`target` 값에서 encoder count를 빼면 의미가 없습니다.

effort 계열은 짝이 없습니다. `setpoint_mode`가 `ActuatorEffort`일 때 `setpoint` 값은 정격
전류의 0.1% 단위이고 측정값 `actuators.current_mA` 필드는 mA라, 두 값을 직접 비교할 수 없습니다.

> [!TIP]
> 이 장의 내용은 다음 예제로 확인할 수 있습니다.
>
> - [`14_read_state.cpp`](../../cpp/examples/14_read_state.cpp): 필드를 차례로 출력하며 `run()`을
>   호출하기 전에 `setpoint_mode` 필드가 `None`인 것과 두 호출이 각각 버퍼를 개별적으로
>   읽는 것을 확인합니다.
> - [`15_tactile.cpp`](../../cpp/examples/15_tactile.cpp): 접촉이 없는 상태에서 `set_tactile_bias()`로
>   bias를 설정하고, 이후 bias와의 차이를 finger와 palm 영역별로 갱신해 출력합니다. 토크를 걸지 않습니다.

## 8. Diagnostics

[`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics)는 로봇 핸드와 제어·통신 루프의 상태를 한 구조체에 모은 것이며, [`get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics)가 반환합니다.
호출은 다음 한 줄입니다.

```cpp
const ah2::Diagnostics diagnostics = hand.get_diagnostics();
```

매 cycle 읽는 루프에서는 `HandState` 구조체와 같이 `Diagnostics`를 한 번 만들어 두고 출력 인자를 받는
`get_diagnostics()`로 채우십시오([6.7 HandState](#7-handstate)). 길이가 이미 맞으면 할당하지 않습니다.

```cpp
ah2::Diagnostics diagnostics(hand.get_description());   // 루프 밖에서 한 번 만듭니다

// 매 cycle
hand.get_diagnostics(diagnostics);
```

`alert` 필드는 나머지 필드를 SDK가 요약한 값입니다. 감시나 화면 표시는 `alert` 하나로 시작하고, `None`이
아니면 아래 필드에서 원인을 찾습니다.

| `alert` | 조건 |
|---|---|
| `Error` | `Faulted`, actuator 프레임이 끊김, `issue`가 기록된 actuator가 있음, `Running`에서 enable이 풀린 actuator가 있음 |
| `Warn` | `issue` 없이 오류 코드만 보고한 actuator가 있음, tactile 프레임이 끊김, `loop_health.period_ms`가 3 ms 이상 |
| `None` | 위 조건이 하나도 없음 |

`Disconnected` 상태에서는 언제나 `None`입니다. `connection_mode`가 쓰지 않는 프레임과 actuator는 보지 않습니다.

제어·통신 루프가 정상적으로 동작하는 동안 각 필드는 기대 값 열의 값을 가집니다. 값이 다르면 오른쪽 열의 절을
보십시오.

| 필드 | 기대 값 | 다를 때 볼 곳 |
|---|---|---|
| `lifecycle` | `Running` | `Faulted`이면 [6.9.4 Faulted에서 복구](#94-faulted에서-복구) |
| `homing_state` | `Succeeded` | [6.3 Homing](#3-homing) |
| `error_code` | `0` | `Faulted`로 만든 사건의 번호. [오류 메시지](13_error_messages.md) |
| `actuator_health` | `issue`·오류 없음 | [6.8.1 Actuator 오류](#81-actuator-오류) |
| `link_health` | 모두 2 ms 근처 | [6.8.2 통신 끊김](#82-통신-끊김) |
| `loop_health` | `period_ms` 2 ms 근처 | 아래 |
| `rejected_command_count` | 늘지 않음 | [6.5.2.2 값에 따른 거부](#522-값에-따른-거부) |

한 번의 호출에 두 시점의 값이 섞여 있습니다.

- 호출한 순간의 값: `lifecycle`·`error_code`·`homing_state`·`rejected_command_count` 필드와 `issue`
- 제어·통신 루프가 마지막으로 발행한 cycle의 값: 나머지 필드
- `Faulted`에서는 제어·통신 루프가 멈춘 때의 값으로 고정되므로, `Faulted`가 된 순간의 상태를 그대로 읽을 수
  있습니다. 같은 값이 log 파일에도 표로 남습니다([8.5 Log 기록](08_cpp_logging.md#5-log-기록)).

제어·통신 루프의 상태는 `loop_health`의 네 필드로 확인합니다.

| 필드 | 설명 |
|---|---|
| `loop_health.cycles` | 제어·통신 루프 누적 cycle |
| `loop_health.deadline_misses` | 계산 시간이 목표 주기(2 ms)를 넘긴 cycle 누적 |
| `loop_health.period_ms` | 최근 1초 동안 cycle 시작 사이의 평균 간격 |
| `loop_health.compute_ms` | 마지막 cycle의 계산 시간 |

- `loop_health.cycles`와 `state.timestamp` 필드는 `Faulted` 상태가 아닌 동안 매 cycle 증가하고, `Faulted` 상태가 되면 함께
  멈춥니다. `timestamp` 값이 `0`이면 아직 유효한 상태가 없습니다.
- `period_ms` 값이 3 ms 이상이 되면 `alert`가 `Warn`이 되고 warning log가 한 번 남습니다.

주기 준수 여부는 `deadline_misses` 필드로 확인합니다. 순간적으로 급증한 값보다 일정 구간의 증가율을
확인하십시오. 증가율은 두 값의 증분으로 계산합니다.

```text
miss_rate = Δdeadline_misses / Δcycles
```

임계값은 CPU·payload·controller와 허용 위험에 따라 달라지므로 SDK가 기준을 제시하지 않습니다.

### 8.1 Actuator 오류

`actuator_health` 필드는 actuator마다 [`ActuatorHealth`](07_cpp_api_reference/types_diagnostics.md#actuatorhealth)를
담고, 길이는 `actuator_count`입니다.

| 필드 | 설명 |
|---|---|
| `enabled` | actuator가 Operation Enabled 상태인지. `Running`이 아니면 `false`가 정상 |
| `actuator_error_code` | actuator가 지금 보고하는 오류([`ActuatorErrorCode`](07_cpp_api_reference/types_diagnostics.md#enum-actuatorerrorcode)) |
| `issue` | SDK가 그 actuator에 대해 기록한 문제([`ActuatorIssue`](07_cpp_api_reference/types_diagnostics.md#enum-actuatorissue)). `connect()`·`run()`·`home()`·`clear_fault()`를 시작할 때 지워짐 |

다음은 문제가 있는 actuator를 출력하는 예입니다.

```cpp
const ah2::HandDescription& description = hand.get_description();
const ah2::Diagnostics diagnostics = hand.get_diagnostics();

for (std::size_t i = 0; i < description.actuator_count; ++i) {
  const ah2::ActuatorHealth& actuator = diagnostics.actuator_health[i];
  if (actuator.issue != ah2::ActuatorIssue::None ||
      actuator.actuator_error_code != ah2::ActuatorErrorCode::None) {
    std::cerr << "actuator " << i << ": " << ah2::to_string(actuator.issue) << ", "
              << ah2::to_string(actuator.actuator_error_code) << '\n';
  }
}
```

오류를 보고한 actuator는 다음과 같이 다뤄집니다.

- `alert`: `issue` 없이 오류 코드만 있으면 `Warn`, `issue`가 기록되면 `Error`
- 명령: 오류를 보고하거나 enable되지 않은 actuator는 명령 적용 대상에서 제외됩니다. 위치는 측정 위치를, effort는
  `0`을 보냅니다. 위치 `0`을 보내면 로봇 핸드가 급격히 움직이기 때문입니다.
- 해제: 제어·통신 루프가 그 actuator의 오류 해제를 반복 시도합니다.
- 멈춤: `hand_safety_policy` 필드가 정합니다([6.1.2.2 안전 정책](#122-안전-정책)). 기본값 `Safe`에서는 이번 운전의
  3번째 오류나 100 ms 안에 해제되지 않은 오류에서 quick stop → `Faulted` 상태입니다.
- log: 그 전까지의 오류는 `actuator 2 OverCurrentError (0x2310), 1 of 3`처럼 횟수와 함께 warning log로 남습니다.

값별 조치는 [13.9.1 Actuator 오류 코드](13_error_messages.md#91-actuator-오류-코드)에, `issue`가 기록되는 때는
[13.9.2 Actuator issue](13_error_messages.md#92-actuator-issue)에 있습니다.

`disabled_actuators` 필드에 지정한 actuator는 모든 필드가 기본값(`false`, `None`, `None`)입니다. 지정한 목록을
함께 남겨야 "정상이어서 오류가 없는 actuator"와 "감시 대상이 아닌 actuator"를 구분할 수 있습니다.

### 8.2 통신 끊김

SDK는 로봇 핸드의 프레임마다 도착 간격을 재서 `link_health` 필드에 담습니다. `link_health` 필드는
`std::vector<float>`이고, 순서와 프레임 이름은
[`HandDescription`](07_cpp_api_reference/types_description.md#handdescription)의 `frame_names` 필드를 따릅니다.

| `frame_names` 값(Gen2·Gen2B) | 프레임 |
|---|---|
| `position` · `velocity` · `current` · `status_word` | actuator 프레임 4개 |
| `thumb` · `index` · `middle` · `ring` · `baby` | finger tactile 프레임 5개 |
| `palm1_upper` · `palm1_lower` · `palm2` | palm tactile 프레임 3개 |

다음은 프레임마다 이름과 값을 출력하는 예입니다.

```cpp
for (std::size_t i = 0; i < description.frame_names.size(); ++i) {
  std::printf("%s %.2f\n", description.frame_names[i].c_str(), diagnostics.link_health[i]);
}
```

| 값 | 뜻 |
|---|---|
| 양수 | 최근 1초 동안의 평균 간격(ms). 정상이면 2 ms 근처 |
| `0` | 이번 연결에서 한 번도 오지 않음 |
| `-1` | 100 ms 동안 오지 않아 끊긴 것으로 봄 |

연결 뒤 1초가 지나도 한 번도 오지 않은 프레임도 끊긴 것으로 보고 warning log를 남깁니다. 프레임이 끊겼을 때의
동작은 다음과 같습니다.

| 끊긴 프레임 | 동작 |
|---|---|
| actuator 프레임 | `Faulted`(E403). `Connected`에서도 같음 |
| tactile 프레임, `tactile_safety_policy`가 `StrictSafe`이고 `Running` | quick stop → `Faulted`(E403) |
| tactile 프레임, 그 밖 | warning log |

- actuator 프레임이 끊기거나 프레임을 보내지 못하면(E404) SDK는 아무것도 보내지 않습니다. 보낸 프레임이 로봇
  핸드에 닿는지 알 수 없기 때문이며, 이때 actuator는 마지막으로 받은 명령을 유지할 수 있습니다.
- 통신이 복구되어도 `Faulted` 상태는 저절로 풀리지 않습니다.
  [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault)를 호출하십시오([6.9.4 Faulted에서 복구](#94-faulted에서-복구)).

### 8.3 Diagnostics 기록

SDK는 `Faulted` 상태가 된 순간과, 애플리케이션 코드 밖에 원인이 있는 실패(E3xx 이상)가 난 순간의 `Diagnostics`를 log
파일에 표로 남깁니다([8.5 Log 기록](08_cpp_logging.md#5-log-기록)). 애플리케이션이 따로 진단 기록을 남길 때는 나중에 원인을 추적할 수 있도록
다음 항목을 같은 시각에 남기십시오.

- `state.timestamp` 필드와 읽은 시점의 monotonic 시각
- [`ActuatorState`](07_cpp_api_reference/types_state.md#actuatorstate)의 position·velocity·current
- [`JointState`](07_cpp_api_reference/types_state.md#jointstate)의 position
- `state.commanded` 필드 전체
- 함께 읽은 `Diagnostics` 전체
- [`get_max_effort()`](07_cpp_api_reference/hand.md#handget_max_effort)·
  [`get_joint_position_config()`](07_cpp_api_reference/hand.md#handget_joint_position_config)·
  [`get_joint_impedance_config()`](07_cpp_api_reference/hand.md#handget_joint_impedance_config)가 반환하는 설정값

한 번의 호출로 얻은 `Diagnostics`에는 두 시점이 섞여 있으므로, 기록을 맞출 때는 cycle 번호가 아니라
`state.timestamp` 필드와 monotonic 시각을 사용하십시오.

`setpoint` 필드는 `setpoint_mode` 필드와 함께 기록하십시오. `setpoint` 값의 단위가 `setpoint_mode`에 따라
달라지고, `setpoint_mode`가 `None`이면 명령이 적용되지 않은 cycle이라 명령을 변환한 값이 없습니다. 이때 NaN인
`setpoint` 값을 `0`으로 바꿔 기록하면 무토크 명령과 구분되지 않습니다.

> [!TIP]
> 이 장의 내용은 다음 예제로 확인할 수 있습니다.
>
> - [`16_diagnostics.cpp`](../../cpp/examples/16_diagnostics.cpp): 진단 값만 읽어 출력하는
>   monitor입니다. `alert`와 `loop_health` 필드, 구간별 증가율, actuator의 `issue`와 오류 코드를 갱신해 출력하고,
>   종료할 때 8.3의 기록 항목을 한 번에 출력합니다. 토크를 걸지 않으므로 다른 프로그램과 함께 실행할 수
>   있습니다.

## 9. 오류 처리

이 장은 SDK 호출이 실패했을 때 그것을 알아채고 제어를 다시 시작하는 방법과, 프로그램이 끝날 때 로봇 핸드가
어떻게 멈추는지를 다룹니다. 여기서 호출 실패는 `connect()`·`run()`·`home()` 같은 호출이 요청한 동작을 끝내지
못한 경우이며, SDK는 이를 항상 예외로 알립니다.

다음 그림은 오류가 시작되는 두 곳(애플리케이션의 호출, 로봇 핸드나 CAN의 fault)에서 예외·`lifecycle`·log가
애플리케이션까지 가는 길입니다.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/error_handling/error_handling_dark.svg">
  <img src="../assets/error_handling/error_handling.svg" alt="오류가 시작되는 두 곳에서 예외, lifecycle, log가 애플리케이션까지 가는 길">
</picture>

이름이 비슷한 세 가지를 구별하십시오.

| 종류 | 내용 | 확인 방법 | 절 |
|---|---|---|---|
| 호출 실패 | 호출이 요청한 동작을 끝내지 못함 | 예외 | 9.1~9.3 |
| `Faulted` | 오류로 SDK가 통신과 제어를 멈춘 상태 | `lifecycle` 값 | [6.9.4 Faulted에서 복구](#94-faulted에서-복구) |
| actuator 오류 | actuator가 보고한 오류. `hand_safety_policy`에 따라 `Faulted`가 됨 | `actuator_health` | [6.8.1 Actuator 오류](#81-actuator-오류) |

값이 유효하지 않아 적용되지 않은 명령은 예외가 아니며, `rejected_command_count` 값과 warning log로
확인합니다([6.5.2.2 값에 따른 거부](#522-값에-따른-거부)).

### 9.1 예외

[`Exception`](07_cpp_api_reference/types_error.md#exception--stdruntime_error)은 `std::runtime_error`를
상속하고 오류 번호를 담습니다. `what()`은 로봇 핸드와 오류 번호를 앞에 붙인 메시지입니다.

다음은 예외에서 번호와 사유를 읽는 예입니다.

```cpp
try {
  hand.run();
} catch (const ah2::Exception& error) {
  const std::uint16_t code = error.code();          // 오류 번호. E202이면 202
  const char* reason       = error.what();          // "[right] [E202] cannot run hand: not connected"
  const bool reconnect     = ah2::can_reconnect(error); // 다시 연결하면 나아질 수 있는 실패인지

  // 세 값의 처리는 애플리케이션이 결정합니다. 구조는 9.3 복구 패턴에 있습니다
}
```

- 번호: 번호별 원인과 조치는 [오류 메시지](13_error_messages.md)에, 백의 자리가 나타내는 확인할 곳은
  [13.1.2 번호 범위](13_error_messages.md#12-번호-범위)에 있습니다. 비교에는
  [`error_code`](07_cpp_api_reference/types_error.md#namespace-error_code)의 상수를 씁니다.
- 재연결: [`can_reconnect()`](07_cpp_api_reference/types_error.md#can_reconnect)는 E3xx·E401·E403·E404에서 `true`를
  반환합니다. PC의 CAN 설정이나 통신처럼 원인을 해결한 뒤 다시 연결하면 나아질 수 있는 실패입니다. 그 밖의
  실패는 같은 이유로 다시 실패하거나 다시 시도하면 finger가 움직이므로, 사람이 원인을 확인해야 합니다.
- log: CAN 설정·통신·actuator처럼 애플리케이션 코드 밖에 원인이 있는 실패(E3xx 이상)는 SDK가 debug level로 log
  파일에 남깁니다. console의 기본 level(`Info`)에서는 보이지 않으므로([8.1 Sink](08_cpp_logging.md#1-sink)),
  애플리케이션 log에는 catch에서 `what()`을 한 번 남기십시오.
- 복구: 절차는 번호가 아니라 lifecycle로 정합니다. 예외를 받은 뒤
  [`get_lifecycle()`](07_cpp_api_reference/hand.md#handget_lifecycle)이 `Faulted`이면
  [6.9.4 Faulted에서 복구](#94-faulted에서-복구)를 따릅니다.

### 9.2 실패 감지

실패를 감지하는 경로는 두 가지이고, 경로마다 감지하는 실패가 다릅니다.

| 경로 | 감지 대상 |
|---|---|
| 예외 | 애플리케이션이 호출한 함수가 실패한 경우 |
| [`get_lifecycle()`](07_cpp_api_reference/hand.md#handget_lifecycle)이나 `Diagnostics`의 `alert` | 제어·통신 루프가 스스로 `Faulted`로 만든 경우 |

호출이 반환한 뒤 `Faulted` 상태가 되는 사건은 다음과 같습니다. 모두 제어·통신 루프가 판정합니다.

- actuator 프레임이 100 ms 동안 오지 않음(E403), `tactile_safety_policy`가 `StrictSafe`일 때 `Running` 상태에서 tactile
  프레임이 끊김(E403)
- 프레임을 보내지 못함(E404)
- `hand_safety_policy`에 따른 actuator 오류 한도(E507)나 해제 제한 시간(E506)
- 제어·통신 루프 내부 오류(E602)

감지할 때 알아 둘 것은 다음과 같습니다.

- 이런 사건은 다음 호출 전까지 예외가 되지 않습니다. `lifecycle` 필드를 주기적으로 읽어야 제때 감지합니다.
  `get_lifecycle()`·[`get_state()`](07_cpp_api_reference/hand.md#handget_state)·`get_diagnostics()`는 `Faulted`에서도
  예외를 던지지 않으므로 감시에 쓸 수 있습니다.
- 예외가 곧 `Faulted` 상태는 아닙니다. [`connect()`](07_cpp_api_reference/hand.md#handconnect)가 실패하면 `Disconnected`,
  [`run()`](07_cpp_api_reference/hand.md#handrun)·[`home()`](07_cpp_api_reference/hand.md#handhome)이 실패하면
  `Connected` 상태입니다. `Faulted` 상태가 되는 호출 실패는 quick stop을 확인하지 못한 경우입니다([6.2.3.2 확인 실패](#232-확인-실패)).
- 다른 스레드가 `stop()`을 호출하면 예외 없이 `Running` 상태에서 `Connected` 상태로 바뀝니다. `lifecycle` 필드를 매 주기 확인하는
  9.3.1 구조는 이런 변화까지 반영합니다.

### 9.3 복구 패턴

복구를 어느 단계부터 수행할지는 현재 lifecycle이 결정합니다. 직전에 호출한 함수를 기억할 필요가
없습니다.

| Lifecycle | 재개 지점 |
|---|---|
| `Faulted` | `clear_fault()` ([6.9.4 Faulted에서 복구](#94-faulted에서-복구)) |
| `Disconnected` | `connect()` |
| `Connected` | `run()` |
| `Running` | 곧바로 명령 전송 |

전이 호출은 모두 블로킹입니다. 대기하는 동안 제어·통신 루프는 계속 동작하고 actuator는 마지막
명령을 유지하므로 위험하지는 않지만, 호출한 스레드가 확인에 소요되는 시간만큼 정지합니다.
호출별 시간은 [6.2.2 상태 전이 호출](#22-상태-전이-호출)에 있습니다.

애플리케이션은 lifecycle을 누가 정하느냐에 따라 아래 세 가지 구조로 나눌 수 있습니다. 어느 구조든
예외는 한 곳에서 받으면 됩니다.

| 패턴 | Lifecycle 관리 주체 | catch |
|---|---|---|
| [직접 관리](#931-직접-관리하는-lifecycle) | 루프가 결정합니다. 항상 `Running`을 유지합니다 | 루프 안에 하나 |
| [외부에서 관리](#932-외부에서-관리하는-lifecycle) | 외부가 결정합니다. `run`·`stop`·`disconnect`를 지시받습니다 | 요청 처리 함수에 하나 |
| [실패 시 종료](#933-실패-시-종료) | 결정하지 않습니다. 순서대로 호출하고 실패하면 종료합니다 | 전체를 감싸는 하나 |

세 예제에서 `ah2::` 접두어가 없는 이름은 애플리케이션이 채울 자리이고, 필요한 항목은 각 예제
상단의 선언에 명시했습니다.

#### 9.3.1 직접 관리하는 lifecycle

직접 관리하는 구조는 매 주기 lifecycle을 확인해 미완료 단계를 수행한 뒤 명령을 전송합니다. 첫
주기에는 `Disconnected` 상태이므로 같은 switch가 초기 연결까지 처리합니다.

루프가 담당하는 것은 lifecycle을 `Running`으로 유지하는 일이고, 명령의 출처는 무관합니다.
`next_command()`는 코드에 고정한 궤적일 수도, 파일에서 읽은 기록일 수도, 상위 제어기가 전송한
목표일 수도 있습니다. 다만 상위에서 수신하는 경우라면 복구하는 동안 상위와의 통신이 중단된다는 점을
감안하십시오. 상위가 중단을 허용하지 못하면 9.3.2 구조가 적합합니다.

다음은 lifecycle 확인과 명령 전송을 한 루프에 둔 예입니다. 다시 연결하면 나아질 수 있는 실패(`can_reconnect()`가 `true`)만
다음 주기에 이어 가고, 그 밖의 실패는 루프를 끝냅니다.

```cpp
#include <cstdio>
#include <string>
#include <aidin_hand2/aidin_hand2.hpp>

namespace ah2 = aidin_hand2;

// ------------------------------ Application ---------------------------------
// 목표를 만드는 방법과 주기를 맞추는 방법은 application마다 다릅니다

bool shutdown_requested()
{
  // 종료 신호를 확인해 반환합니다
  return false;
}

void next_command(ah2::JointPositionCommand& command)
{
  // 이번 주기에 보낼 목표를 command.target에 채웁니다. 여기서는 Gen2·Gen2B의 고정 자세를 예로 들었습니다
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

    // manager가 scope를 벗어나면 소유한 hand를 파기합니다. 파기는 quick stop을 확인하고
    // 연결을 끊으므로 stop()·disconnect()를 따로 부르지 않아도 됩니다
    ah2::HandManager manager;
    ah2::Hand hand = manager.create(config);
    hand.set_max_effort(1000.0);   // lifecycle과 무관하므로 여기서 설정합니다

    // hand의 길이로 한 번 만들고 주기마다 target만 다시 채웁니다
    ah2::JointPositionCommand command(hand.get_description());

    // 마지막으로 출력한 사유. 주기마다 반복되는 실패는 한 번만 출력합니다
    std::string last_error;

    // 다시 시도해도 되는 실패를 본 뒤에만 Faulted를 해제합니다
    bool retry_allowed = false;

    while (!shutdown_requested()) {
      try {
        switch (hand.get_lifecycle()) {
          case ah2::HandLifecycle::Faulted:
            if (!retry_allowed) break;   // 아래 set_command()가 원인 번호를 던집니다
            hand.clear_fault();
            hand.run();
            break;
          case ah2::HandLifecycle::Disconnected: hand.connect(); [[fallthrough]];
          case ah2::HandLifecycle::Connected:    hand.run();     break;
          case ah2::HandLifecycle::Running:      break;
        }
        next_command(command);
        hand.set_command(command);
        retry_allowed = false;
        last_error.clear();
      } catch (const ah2::Exception& error) {
        // actuator·호출 순서·SDK 내부 실패는 주기마다 같은 이유로 실패하므로 사람이 확인해야 합니다
        if (!ah2::can_reconnect(error)) {
          std::fprintf(stderr, "%s\n", error.what());
          return 1;
        }
        // 이 주기를 건너뛰면 다음 주기의 switch가 남은 단계를 수행합니다
        retry_allowed = true;
        if (last_error != error.what()) std::fprintf(stderr, "%s\n", error.what());
        last_error = error.what();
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
- `Faulted` 상태를 처음 본 주기: `clear_fault()`를 바로 호출하지 않고, `set_command()`가 던지는 원인 번호를
  `can_reconnect()`로 먼저 판단합니다. actuator 오류면 루프가 끝나고, 통신이 끊긴 것이면 다음 주기에
  `clear_fault()`부터 수행합니다. `Faulted` 상태는 두 주기 사이에도 생길 수 있기 때문입니다.
- switch를 try 안에 둔 이유: 복구 호출의 실패도 같은 catch가 잡고, 첫 주기의 초기 연결도 같은 코드가 처리하고,
  예외 없는 lifecycle 변화([6.9.2 실패 감지](#92-실패-감지))도 반영하기 때문입니다.
- `get_lifecycle()`은 값 하나를 읽을 뿐이므로 매 주기 호출해도 부담이 없습니다.

#### 9.3.2 외부에서 관리하는 lifecycle

외부에서 관리하는 구조는 외부가 `run`·`stop`·`disconnect`까지 지시합니다. 루프가 스스로 `run()`을
호출하면 사용자가 내린 `stop()` 지시를 무효화하게 되므로, 9.3.1의 switch를 사용하지 마십시오.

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

    // manager가 scope를 벗어나면 소유한 hand를 파기하며 quick stop까지 확인합니다
    ah2::HandManager manager;
    ah2::Hand hand = manager.create(config);

    // hand의 길이로 한 번 만들고 요청마다 target만 바꿉니다
    ah2::JointPositionCommand command(hand.get_description());

    while (!shutdown_requested()) {
      // 명령이 없는 동안에도 Faulted가 될 수 있으므로 상태는 계속 내보냅니다.
      // get_diagnostics()는 Faulted에서도 예외를 던지지 않습니다
      send_state(hand.get_diagnostics());

      if (auto request = poll_request(); request) {
        try {
          switch (request->kind) {
            case Kind::Connect:    hand.connect();                     break;
            case Kind::Disconnect: hand.disconnect();                  break;
            case Kind::Run:        hand.run();                         break;
            case Kind::Stop:       hand.stop();                        break;
            case Kind::Home:       hand.home();                        break;
            case Kind::ClearFault: hand.clear_fault();                 break;
            case Kind::Command:
              command.target = request->target;   // 길이가 다르면 set_command()가 E109를 던집니다
              hand.set_command(command);
              break;
          }
          send_response(*request, true, "");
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

실패 시 종료하는 구조는 한 번 실행하고 종료하는 프로그램에서 전체를 하나의 try로 감쌉니다. 복구할
이유가 없으므로 실패하면 그대로 종료합니다. homing만 수행하는 캘리브레이션, 상태를 한 번 읽는
진단 도구, 정해진 자세를 재생하는 테스트가 해당합니다. 실패하면 원인을 해결한 뒤 다시
실행합니다.

다음은 logging 설정부터 종료까지 순서대로 호출하는 예입니다. AIDIN Hand Gen2가 실제로 움직이므로
`target`과 effort 상한은 환경에 맞게 변경하십시오. log 설정은 [C++ 로깅](08_cpp_logging.md)에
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

  // main을 벗어날 때 소유한 hand를 파기하며 quick stop까지 확인하므로,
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
    hand.set_command(command);
    std::this_thread::sleep_for(std::chrono::seconds(1));
  } catch (const ah2::Exception& error) {
    std::fprintf(stderr, "%s\n", error.what());   // console에도 사유를 남깁니다
    exit_code = 1;
  }

  ah2::flush_log();
  return exit_code;
}
```

### 9.4 Faulted에서 복구

`Faulted` 상태에서 나가는 함수는 [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault)와
[`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect) 둘입니다. 다시 제어하려면 다음 순서를 따릅니다.

1. `error_code` 필드로 `Faulted` 상태로 만든 원인을 확인하고, [오류 메시지](13_error_messages.md)의 조치로
   해결합니다.
2. `clear_fault()`를 호출합니다. 성공하면 `Connected` 상태입니다.
3. `run()`을 호출합니다. `auto_home=false`이면 [`home()`](07_cpp_api_reference/hand.md#handhome)도 호출해야
   `Idle`이 아닌 명령이 통과합니다.

```cpp
hand.clear_fault();   // 성공하면 Connected
hand.run();           // auto_home=true이면 homing까지 여기서 끝납니다
```

`Faulted` 상태에서 호출한 `clear_fault()`는 아래 단계를 차례로 거칩니다. 어느 단계에서 실패하든 실패한 번호가 새
`error_code`가 되고 `Faulted` 상태로 남습니다.

| 단계 | 제한 시간 | 실패하면 |
|---|---|---|
| 연결 종료 → 재연결 | 10 s | E3xx·E401·E601·E203. 연결을 닫음 |
| `error_code`·`issue` 지움, `homing_state` `NotRun`, 명령 `Idle` | 없음 | 없음 |
| 대기 | 1 s | 그 사이 생긴 사건의 번호(예: E403)·E203. 연결을 닫음 |
| actuator 오류 해제 | 1 s | E501·E506. 연결은 유지 |

- E203은 다른 스레드의 `disconnect()`가 대기를 끊은 경우입니다.
- 실패해도 `homing_state` 필드의 `NotRun`과 명령 `Idle`은 그대로 남습니다. 원인을 해결한 뒤 다시 호출하십시오.
- SDK는 `Faulted` 상태를 스스로 해제하지 않습니다. 자동으로 다시 시도하려면 9.3.1처럼 애플리케이션이
  `can_reconnect()`로 판단해 `clear_fault()`를 호출합니다.
- `max_effort` 값, controller 설정, tactile bias는 유지됩니다.

`Connected` 상태에서 호출한 `clear_fault()`는 연결을 유지한 채 actuator 오류만 해제하고, `homing_state` 필드는
그대로입니다. `run()`이 E502로 거부될 때 오류를 해제하는 방법입니다.

### 9.5 프로그램이 끝날 때

`Running`인 로봇 핸드를 멈추는 정상 경로는 hand를 파기하는 것입니다. `HandManager`가 scope를 벗어나거나
[`destroy()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy)·
[`destroy_all()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy_all)을 호출하면 quick stop을 확인한 뒤
연결을 끊습니다. 9.3의 예제가 `HandManager`를 `try` 밖이나 `main()`의 맨 앞에 두는 이유입니다.

파기 경로를 지나지 않고 프로그램이 끝나는 경우에 SDK는 다음과 같이 동작합니다.

| 프로그램이 끝나는 방식 | SDK의 동작 |
|---|---|
| `exit()`인데 파기되지 않은 hand가 있음(예: static `HandManager`) | 파기와 같이 닫음: quick stop 확인 → 연결 끊음 |
| 잡지 않은 예외(`std::terminate`), `quick_exit()` | `Running`인 hand에 quick stop → 최대 100 ms 대기 → 종료 |
| 애플리케이션이 처리하지 않는 signal | 아래 signal 표 |

`connect()`할 때 SDK는 아래 signal 중 애플리케이션이 처리기를 설치하지 않았고 막지도 않은 것에 처리기를
설치합니다. 처리기는 다음과 같이 동작하므로, 프로그램은 SDK가 없을 때와 같이 끝나거나 멈춥니다.

`Running`인 hand에 quick stop → 최대 100 ms 대기 → signal을 기본 동작으로 되돌림 → 같은 signal을 다시 발생

| 종류 | signal | 이후 |
|---|---|---|
| 종료 | `SIGHUP` `SIGINT` `SIGQUIT` `SIGPIPE` `SIGTERM` | 프로그램이 끝남 |
| 일시 정지 | `SIGTSTP`(`Ctrl-Z`) `SIGTTIN` `SIGTTOU` | 프로그램이 멈춤. `SIGCONT`로 재개하면 hand는 `Connected`이고 처리기가 다시 설치됨 |
| crash | `SIGABRT` `SIGBUS` `SIGFPE` `SIGILL` `SIGSEGV` | 프로그램이 끝남 |

- quick stop을 보냈으면 stderr에 `[aidin_hand2] quick stop sent before the signal acts` 한 줄이 남습니다.
- SDK의 스레드는 종료·일시 정지 signal을 막아 두므로, 이 signal은 애플리케이션의 스레드가 받습니다.

애플리케이션이 처리기를 설치한 signal은 SDK가 바꾸지 않습니다. 이때는 처리기가 루프를 끝내고 hand를 파기
경로로 보내야 합니다. SDK 예제는 다음과 같이 종료 요청만 기록하고, 루프가 끝난 뒤 `HandManager`의 소멸자가
quick stop을 확인합니다.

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
> 다음 경우에는 SDK가 quick stop을 보낼 수 없어 actuator가 마지막 명령을 유지할 수 있습니다. 이때 로봇 핸드를
> 멈추려면 로봇 핸드의 전원을 차단해야 합니다.
>
> - `SIGKILL`·`SIGSTOP`을 받거나 `_exit()`로 끝남
> - debugger가 프로그램을 일시 정지함
> - 제어·통신 루프의 스레드 안에서 crash가 발생함
> - PC 전원이 꺼지거나 CAN cable·adapter가 분리됨

> [!TIP]
> 이 장의 내용은 다음 예제로 확인할 수 있습니다. 뒤의 세 항목이 9.3의 세 구조에 각각 대응합니다.
>
> - [`17_fault_recovery.cpp`](../../cpp/examples/17_fault_recovery.cpp): 예외를 처리하며 번호의 백의 자리로
>   점검 대상을 구분하고, `Faulted` 상태에서 `clear_fault()`로 복구해 명령을 다시 전송합니다. 복구 시도 횟수에
>   상한을 둡니다.
> - [`18_self_managed.cpp`](../../cpp/examples/18_self_managed.cpp): 9.3.1의 구조입니다. 매 cycle
>   lifecycle을 읽어 빠진 단계를 채우므로 첫 cycle이 초기 연결을 수행합니다.
> - [`19_external_server.cpp`](../../cpp/examples/19_external_server.cpp) ·
>   [`19_external_client.cpp`](../../cpp/examples/19_external_client.cpp): 9.3.2의 구조입니다. server가
>   로봇 핸드를 소유하고 client는 요청만 보냅니다. server를 먼저 실행하십시오.
> - [`20_exit_on_failure.cpp`](../../cpp/examples/20_exit_on_failure.cpp): 9.3.3의 구조입니다. 첫
>   실패에서 종료하며, 소멸자가 실패 경로에서도 동작하도록
>   [`HandManager`](07_cpp_api_reference/hand_manager.md#handmanager)를 `try` 밖에 선언합니다.
