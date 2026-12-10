[← AIDIN Hand Gen2 SDK](../../README.ko.md) | [English](../en/06_cpp_usage_guide.md) | 한국어

# C++ 사용 가이드

이 문서는 SDK를 애플리케이션에 연결해 제어하는 방법을 설명합니다. 먼저
[5. 빌드와 설치](05_sdk_build_and_install.md)를 마치십시오.

모든 심볼은 `aidin_hand2` 네임스페이스에 있고, 이 문서의 코드는 `ah2`를 alias로 사용합니다. 심볼과 필드 목록은
[7. C++ API 레퍼런스](07_cpp_api_reference.md)에 있습니다.

예제는 [`cpp/examples/`](../../cpp/examples)에 있고 SDK를 빌드할 때 함께 만들어지므로, `cpp/build/` 아래의
같은 이름의 실행 파일을 실행합니다. 인자 3개의 기본값은 `left`·`can0`·`gen2`입니다.

다음은 인자 3개를 모두 지정해 `04_homing` 예제를 실행하는 예입니다.

```bash
./cpp/build/04_homing left can0 gen2      # [left|right] [interface] [gen2|gen2b]
```

모든 예제는 결과를 터미널에 출력합니다. `Ctrl-C`·`Ctrl-Z`를 입력하면 반복 중단 → stop 확인 → 연결 끊음 →
종료 순으로 끝납니다. 예제마다 첫 주석에 확인 대상과 AIDIN Hand Gen2가 실제로 움직이는지를 적었으므로 실행
전에 읽으십시오.

[`22_hand_console.cpp`](../../cpp/examples/22_hand_console.cpp) 예제로 이 문서의 내용을 한 화면에서 확인할 수 있습니다.
숫자 키로 lifecycle 함수를 호출하고, 문자 키로 예시 자세의 명령을 전달하거나 설정을 바꾸며, `HandState`·`Diagnostics`·설정 값·SDK
log를 100 ms마다 다시 그립니다. 140열 60행 이상의 터미널에서 실행하고, `Esc` 키로 종료합니다.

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
&nbsp;&nbsp;[**3. 호밍**](#3-호밍)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[3.1 기본 동작](#31-기본-동작)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[3.2 비동기 실행](#32-비동기-실행)<br>
&nbsp;&nbsp;[**4. 제어 설정**](#4-제어-설정)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[4.1 Max effort 설정](#41-max-effort-설정)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[4.2 Controller 설정](#42-controller-설정)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[4.2.1 Joint position controller](#421-joint-position-controller)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[4.2.2 Joint impedance controller](#422-joint-impedance-controller)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[4.3 동작 범위 clamp 설정](#43-동작-범위-clamp-설정)<br>
&nbsp;&nbsp;[**5. 명령**](#5-명령)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.1 명령 타입](#51-명령-타입)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.1.1 Joint position](#511-joint-position)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.1.2 Joint impedance](#512-joint-impedance)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.1.3 Actuator position](#513-actuator-position)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.1.4 Actuator effort](#514-actuator-effort)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.1.5 Idle](#515-idle)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.2 검사와 clamp](#52-검사와-clamp)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.2.1 상태에 따른 거부](#521-상태에-따른-거부)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.2.2 값에 따른 거부](#522-값에-따른-거부)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.2.3 동작 범위 clamp](#523-동작-범위-clamp)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[5.3 명령 유지](#53-명령-유지)<br>
&nbsp;&nbsp;[**6. Kinematics**](#6-kinematics)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[6.1 변환 함수](#61-변환-함수)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[6.2 능동 관절과 수동 관절](#62-능동-관절과-수동-관절)<br>
&nbsp;&nbsp;[**7. HandState**](#7-handstate)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[7.1 액추에이터와 관절](#71-액추에이터와-관절)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[7.2 TactileState](#72-tactilestate)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[7.2.1 영역별 값](#721-영역별-값)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[7.2.2 Taxel 하나의 값](#722-taxel-하나의-값)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[7.2.3 Bias 제거](#723-bias-제거)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[7.3 CommandedState](#73-commandedstate)<br>
&nbsp;&nbsp;[**8. Diagnostics**](#8-diagnostics)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.1 알림 수준](#81-알림-수준)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.2 Lifecycle](#82-lifecycle)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.3 호밍 상태](#83-호밍-상태)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.4 Error code](#84-error-code)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.5 액추에이터 상태](#85-액추에이터-상태)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.5.1 상태 값](#851-상태-값)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.5.2 오류를 보고한 액추에이터](#852-오류를-보고한-액추에이터)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.6 통신 상태](#86-통신-상태)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.6.1 상태 값](#861-상태-값)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.6.2 통신 끊김](#862-통신-끊김)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.7 제어·통신 루프 상태](#87-제어통신-루프-상태)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.8 거부된 명령 수](#88-거부된-명령-수)<br>
&nbsp;&nbsp;[**9. 오류 확인과 복구**](#9-오류-확인과-복구)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.1 예외](#91-예외)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.2 거부](#92-거부)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.3 Faulted 상태](#93-faulted-상태)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.4 Log](#94-log)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.5 복구](#95-복구)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.5.1 Lifecycle별 다음 호출](#951-lifecycle별-다음-호출)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.5.2 복구 결정](#952-복구-결정)<br>
&nbsp;&nbsp;[**10. 프로그램 종료**](#10-프로그램-종료)

## 1. HandManager와 Hand

### 1.1 타입

애플리케이션은 [`HandManager`](07_cpp_api_reference/hand_manager.md#handmanager-클래스) 클래스와
[`Hand`](07_cpp_api_reference/hand.md#hand-클래스) 클래스로 AIDIN Hand Gen2에 접근합니다. `HandCore`는 로봇 핸드의 연결, 상태,
제어를 담당하는 SDK 내부 객체이며, 사용자는 `Hand` 클래스를 통해서만 `HandCore` 객체에 접근합니다.

- `HandManager`: `HandCore` 객체를 생성하고 파기하는 factory. `Hand` 객체를 반환합니다
- `Hand`: `HandCore` 객체 하나를 가리키는 핸들. 연결·제어·설정·조회를 수행합니다

### 1.2 HandConfig

[`HandConfig`](07_cpp_api_reference/types_config.md#handconfig-구조체) 구조체는 `Hand` 클래스의 동작을 설정합니다.
`interface_name`·`hand_side`·`hand_model` 필드는 생성자 인자로 지정하고, 나머지 필드는 기본값이 있습니다.

다음은 생성자 인자 3개를 전달하고 나머지 필드를 바꾸는 예입니다.

```cpp
// 예시 값입니다
ah2::HandConfig config{"can0", ah2::HandSide::Left, ah2::HandModel::Gen2};  // 생성자 인자 3개는 필수
config.auto_home              = false;
config.rt_cpu_affinity        = -1;
config.disabled_actuators     = {};                                   // 예: {3, 7}
config.connection_mode        = ah2::ConnectionMode::TactileIncluded;
config.actuator_safety_policy = ah2::SafetyPolicy::Safe;
config.tactile_safety_policy  = ah2::SafetyPolicy::LooseSafe;
```

| 필드 | 타입 | 기본값 | 설명 |
|---|---|---|---|
| `interface_name` | `std::string` | 필수 | CAN interface 이름 |
| `hand_side` | [`HandSide`](07_cpp_api_reference/types_description.md#handside-열거형) | 필수 | 로봇 핸드 좌우 구분 (왼손/오른손) |
| `hand_model` | [`HandModel`](07_cpp_api_reference/types_description.md#handmodel-열거형) | 필수 | 로봇 핸드 모델 (`Gen2`/`Gen2B`) |
| `auto_home` | `bool` | `true` | [`run()`](07_cpp_api_reference/hand.md#handrun)의 자동 호밍 여부. `homing_state` 값이 `Succeeded`가 아닐 때만 수행 |
| `rt_cpu_affinity` | `int` | `-1` | 제어·통신 루프 스레드를 고정할 CPU 번호(`-1`: 고정 없음) |
| `disabled_actuators` | `std::vector<int>` | `{}` | 사용하지 않을 [액추에이터 인덱스](01_specification.md#23-액추에이터) |
| `connection_mode` | [`ConnectionMode`](07_cpp_api_reference/types_config.md#connectionmode-열거형) | `TactileIncluded` | 로봇 핸드 연결 모드 |
| `actuator_safety_policy` | [`SafetyPolicy`](07_cpp_api_reference/types_config.md#safetypolicy-열거형) | `Safe` | 액추에이터 오류에 적용하는 안전 정책 |
| `tactile_safety_policy` | [`SafetyPolicy`](07_cpp_api_reference/types_config.md#safetypolicy-열거형) | `LooseSafe` | 촉각 데이터 수신 끊김에 적용하는 안전 정책 |

`disabled_actuators` 필드는 전원을 인가하지 않을 액추에이터를 지정합니다. SDK는 지정한 액추에이터를 제외한 나머지
액추에이터로 로봇 핸드를 구동합니다.
되도록 **손가락 단위**로 지정하십시오.

`connection_mode` 필드의 값은 다음 기준으로 지정합니다.

- `TactileIncluded`(기본값): 촉각 센서를 사용할 경우
- `TactileExcluded`: 촉각 센서가 없거나 사용하지 않는 경우
- `TactileOnly`: 액추에이터 없이 촉각 센서만 사용할 경우. [`run()`](07_cpp_api_reference/hand.md#handrun)·
  [`home()`](07_cpp_api_reference/hand.md#handhome) 함수는 E104 예외를 던집니다

`actuator_safety_policy` 필드는 액추에이터 오류에, `tactile_safety_policy` 필드는 촉각 데이터 수신 끊김에 적용할
안전 정책을 설정합니다. 기본값은 `actuator_safety_policy` 필드가 `Safe`, `tactile_safety_policy` 필드가 `LooseSafe`입니다.
값은 다음 기준으로 지정합니다.

- `Safe`: 액추에이터의 `UnderVoltageError`는 1 s 안에 해제되면 허용하고, `Running` 상태의 촉각 데이터 수신
  끊김을 허용하는 경우
- `StrictSafe`: `UnderVoltageError`도 다른 액추에이터 오류처럼 100 ms 안에 해제되지 않으면 `Faulted` 상태로 전환하고,
  `Running` 상태의 촉각 데이터 수신 끊김에도 `Faulted` 상태로 전환해야 하는 경우
- `LooseSafe`: 촉각 데이터 수신 끊김이 있어도 동작해야 하는 경우. `actuator_safety_policy` 필드에서는 개발·하드웨어 점검에서
  액추에이터 오류가 있어도 동작해야 하는 경우

> [!WARNING]
> `actuator_safety_policy` 필드가 `LooseSafe`이면 액추에이터 오류가 반복되어도 로봇 핸드가 멈추지 않습니다. 개발과 하드웨어
> 점검에만 사용하십시오. 연결할 때 SDK가 warning log를 남깁니다.

### 1.3 생성과 소멸

[`create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate) 함수는 `HandCore` 객체를 생성하고, 생성한 `HandCore` 객체를
가리키는 `Hand` 객체를 반환합니다. 통신 연결은
[`connect()`](07_cpp_api_reference/hand.md#handconnect) 함수가 수행합니다.

다음은 `HandManager` 객체를 만들고 `Hand` 객체를 생성하는 예입니다.

```cpp
ah2::HandManager manager;
ah2::Hand hand = manager.create(config);
```

- [`destroy()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy)·
  [`destroy_all()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy_all) 함수 호출과 `HandManager` 객체의 소멸은
  `HandCore` 객체를 파기합니다. `Running` 상태에서는 stop 확인 → 통신 연결 끊음 → 파기 순서이고, `Connected`·`Faulted`
  상태에서는 통신 연결 끊음 → 파기 순서입니다.
- 파기된 `HandCore` 객체를 가리키는 `Hand` 객체에서는 상태 전이 함수와 `get_description()` 함수를 제외한 `get_*()` 함수가
  E207 예외를 던지고, `set_*()`·`reset_tactile_bias()` 함수가 `false`를 반환합니다. `get_description()` 함수는 파기
  전과 같은 값을 반환합니다.
- 파기하지 않고 프로그램이 끝날 때의 동작은 [6.10 프로그램 종료](#10-프로그램-종료)를 참고하십시오.
- `Hand` 클래스의 함수는 여러 스레드에서 호출할 수 있습니다. 상태 전이 함수는 동시에 실행되지 않고, 다른 스레드에서
  실행 중인 상태 전이 함수가 끝날 때까지 기다립니다. 예외로 `stop()`·`disconnect()` 함수와 파기는 기다리지 않고 실행 중인
  `connect()`·`run()`·`home()`·`clear_fault()` 함수를 중단하며, 중단된 함수는 예외 없이 반환합니다. 반환한 뒤의
  lifecycle은 `get_lifecycle()` 함수로 확인합니다.

`HandManager` 객체 하나가 여러 `HandCore` 객체를 소유할 수 있습니다. 로봇 핸드 2대는 `interface_name`과 `hand_side` 필드가 다른 설정으로 `create()` 함수를 2회 호출해 만듭니다.

다음은 `can0`의 왼손과 `can1`의 오른손을 만드는 예입니다.

```cpp
ah2::HandConfig left_config{"can0", ah2::HandSide::Left, ah2::HandModel::Gen2};
ah2::HandConfig right_config{"can1", ah2::HandSide::Right, ah2::HandModel::Gen2};
ah2::Hand left  = manager.create(left_config);
ah2::Hand right = manager.create(right_config);
```

### 1.4 HandDescription

상태·명령·설정·진단·kinematics의 배열은 모두 `std::vector`입니다. 배열의 길이와 순서는 로봇 핸드 모델에 따라 다르며
[`HandDescription`](07_cpp_api_reference/types_description.md#handdescription-구조체) 구조체의 필드로 제공됩니다.

`HandDescription` 구조체는 `Hand` 클래스의 [`get_description()`](07_cpp_api_reference/hand.md#handget_description) 함수로
읽습니다. 명령 객체(`JointPositionCommand` 등)와 상태를 읽을 `HandState` 객체는 생성자에 `HandDescription` 구조체를 전달해
만듭니다. 객체의 배열 길이는 전달한 `HandDescription` 구조체의 개수 필드 값과 같습니다.

다음은 `HandDescription` 구조체로 명령 객체와 `HandState` 객체를 만드는 예입니다.

```cpp
const ah2::HandDescription& description = hand.get_description();

ah2::JointPositionCommand command(description);   // target은 길이 active_joint_count, 모두 0
ah2::HandState state(description);                // 모든 배열의 길이는 description의 개수 필드 값
```

다음 표는 `HandDescription` 구조체의 필드 중 배열을 만들 때 쓰는 필드만 나열합니다.

| 필드 | 타입 | 용도 | 값 |
|---|---|---|---|
| `actuator_count` | `std::size_t` | 액추에이터 명령의 길이<br>`ActuatorState`의 길이<br>max effort의 길이<br>`actuator_health`의 길이 | `16` |
| `joint_count` | `std::size_t` | `JointState`의 길이(수동 관절(passive joint) 포함) | `21` |
| `active_joint_count` | `std::size_t` | 관절 명령의 길이<br>`stiffness`의 길이 | `16` |
| `actuator_names` | `std::vector<std::string>` | 액추에이터 인덱스마다 이름 | `thumb_actuator0`부터 16개 |
| `joint_names` | `std::vector<std::string>` | 관절 인덱스마다 이름 | `thumb_joint0`부터 21개 |
| `active_joints` | `std::vector<std::size_t>` | `active_joints[i]`: 관절 명령의 `i`번째 원소에 대응하는 관절 인덱스 | `0, 1, 2, 3, 5, 6, 7, 9, 10, 11, 13, 14, 15, 17, 18, 19` |
| `tactile_areas` | `std::vector<TactileArea>` | 로봇 핸드가 가진 촉각 영역과 순서 | `Thumb`, `Index`, `Middle`, `Ring`, `Baby`, `Palm` |
| `tactile_area_sizes` | `std::vector<std::size_t>` | 촉각 영역별 taxel 개수 | `17, 17, 17, 17, 17, 58` |
| `receive_names` | `std::vector<std::string>` | `comms_health` 수신 필드의 순서와 데이터 종류 이름 | 12개 |
| `transmit_names` | `std::vector<std::string>` | `comms_health` 송신 필드의 순서와 데이터 종류 이름 | `command` 1개 |

`Hand` 객체 없이 `HandDescription` 구조체를 읽을 때는 [`get_description()`](07_cpp_api_reference/types_description.md#get_description-함수) 함수에
`HandModel` 열거형 값을 전달합니다. 호출은 다음 한 줄입니다.

```cpp
const ah2::HandDescription& description = ah2::get_description(ah2::HandModel::Gen2);
```

> [!TIP]
> 1장의 내용은 다음 예제로 확인할 수 있습니다.
>
> - [`01_create_and_destroy.cpp`](../../cpp/examples/01_create_and_destroy.cpp): `Hand` 객체를 만들어
>   연결하고, `Ctrl-C`를 입력받을 때까지 `lifecycle` 필드와 주기 수를 갱신해 출력한 뒤 `destroy()` 함수로 파기합니다.
>   로봇 핸드는 움직이지 않습니다.
> - [`02_two_hands.cpp`](../../cpp/examples/02_two_hands.cpp): 로봇 핸드 2대의 주기가 서로 무관하게
>   진행되는 것을 `Ctrl-C`를 입력받을 때까지 출력합니다.

## 2. Lifecycle

### 2.1 Lifecycle 상태

[`Hand`](07_cpp_api_reference/hand.md#hand-클래스) 클래스의 lifecycle은
[`HandLifecycle`](07_cpp_api_reference/types_state.md#handlifecycle-열거형) 열거형에 정의된 다음 4개 값 중
하나입니다. 현재 lifecycle은 [`get_lifecycle()`](07_cpp_api_reference/hand.md#handget_lifecycle) 함수로 확인합니다.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/lifecycle/lifecycle_dark.svg">
  <img src="../assets/lifecycle/lifecycle.svg" alt="Hand lifecycle 상태 전이">
</picture>

| 값 | 설명 |
|---|---|
| `Disconnected` | 로봇 핸드와 데이터 통신을 시작하지 않은 상태 |
| `Connected` | 데이터를 수신만 하고 송신하지 않는 상태(토크 없음) |
| `Running` | 액추에이터 enable을 확인하고 제어 명령을 송신하는 상태 |
| `Faulted` | SDK가 오류로 통신과 제어를 멈춘 상태([6.9.3 Faulted 상태](#93-faulted-상태)) |

### 2.2 상태 전이 호출

상태 전이 함수는 전이를 확인한 뒤 반환합니다.

| 함수 | 호출 가능 상태 | 성공 후 상태 | 전이 확인 기준 | 제한 시간 |
|---|---|---|---|---|
| [`connect()`](07_cpp_api_reference/hand.md#handconnect) | `Disconnected` | `Connected` | 데이터 수신 확인 | 10 s |
| [`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect) | 모든 상태 | `Disconnected` | `Running`이었으면 액추에이터 stop | 1 s |
| [`run()`](07_cpp_api_reference/hand.md#handrun) | `Connected` | `Running` | 액추에이터 enable<br>`auto_home` 필드가 `true`이고 `homing_state` 필드가 `Succeeded`가 아니면 호밍 완료 | 4 s<br>호밍하면 [22 s](#31-기본-동작) |
| [`stop()`](07_cpp_api_reference/hand.md#handstop) | `Running` | `Connected` | 액추에이터 stop | 1 s |
| [`home()`](07_cpp_api_reference/hand.md#handhome) | `Connected` · `Running` | `Running` | 액추에이터 enable과 호밍 완료 | [22 s](#31-기본-동작) |
| [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) | `Connected` · `Faulted` | `Connected` | `Faulted`에서는 재연결 후 액추에이터 오류 해제, `Connected`에서는 오류 해제만 | `Faulted`: 13 s<br>`Connected`: 3 s |

- 호출 가능 상태가 아니면 E2xx 예외를 던집니다([13.3 E2xx 호출 순서](13_error_messages.md#3-e2xx-호출-순서)).
  `Faulted` 상태에서는 `Faulted` 상태로 전환한 원인의 error code로 던집니다([13.1.3 Faulted에서 거부된 호출](13_error_messages.md#13-faulted에서-거부된-호출)).
- `connect()`·`disconnect()`·`run()`·`stop()` 함수는 이미 성공 후 상태이면 상태 전이 없이 즉시 반환합니다.
- `home()` 함수는 이미 성공 후 상태여도 호밍을 처음부터 다시 실행합니다. `clear_fault()` 함수는 `Connected`
  상태에서도 액추에이터 오류가 있으면 해제합니다.

> [!NOTE]
> 설정 함수([`set_max_effort()`](07_cpp_api_reference/hand.md#handset_max_effort)·
> [`set_controller_config()`](07_cpp_api_reference/hand.md#handset_controller_config)·
> [`set_workspace_clamp()`](07_cpp_api_reference/hand.md#handset_workspace_clamp))와 `get_`으로 시작하는 조회
> 함수는 `Faulted` 상태를 포함한 모든 lifecycle 상태에서 호출할 수 있습니다.

### 2.3 전이 실패

상태 전이 함수는 다음 3가지 경우에 실패하고 예외를 던집니다.

- 시작 검사에서 전이를 시작할 수 없는 경우. 상태를 바꾸지 않고 바로 예외를 던집니다. `run()`·`home()` 함수는
  E104·E307·E403·E501·E502, `connect()` 함수는 E111·E3xx·E601로 던지며, error code별 원인과 조치는
  [13. 오류 메시지와 조치](13_error_messages.md)에 있습니다.
- 제한 시간 안에 전이를 확인하지 못한 경우. 함수별 전이 확인 기준과 제한 시간은
  [6.2.2 상태 전이 호출](#22-상태-전이-호출)에 있습니다.
- 전이를 확인하기 전에 SDK가 오류를 감지해 `Faulted` 상태로 전환한 경우([6.9.3 Faulted 상태](#93-faulted-상태)).
  제한 시간이 끝나기 전이라도 바로 예외를 던집니다.

실패한 뒤의 lifecycle은 다음과 같습니다.

- `connect()` 실패: `Disconnected`
- `disconnect()` 실패: `Disconnected`
- `run()` 제한 시간 초과: `Connected`
- `home()` 제한 시간 초과: `Connected`
- `stop()` 실패: `Faulted`
- `Faulted` 상태로 전환한 경우: `Faulted`
- `clear_fault()` 실패: 호출 전 lifecycle

`run()`·`home()` 함수는 실패하면 `Connected` 상태로 돌아가기 전에 stop 명령을 송신하고, stop을 확인하지 못하면
`Faulted` 상태로 전환됩니다.

> [!NOTE]
> `run()` 함수는 `disabled_actuators` 필드에 지정한 액추에이터와 `actuator_error_code` 필드 값이 `None`이 아닌
> 액추에이터를 뺀 나머지 액추에이터가 모두 enable되면 성공합니다.

> [!TIP]
> 2장의 내용은 다음 예제로 확인할 수 있습니다.
>
> - [`03_lifecycle_walkthrough.cpp`](../../cpp/examples/03_lifecycle_walkthrough.cpp): 숫자 키로
>   전이 함수를 선택해 호출합니다. 어느 lifecycle에서든 모든 함수를 호출할 수 있어 예외를 던지는 경우도
>   확인할 수 있고, 상태 줄이 계속 갱신되므로 CAN 케이블을 분리하면 `Faulted`로 전이하는 과정이
>   나타납니다.

## 3. 호밍

호밍은 액추에이터 위치의 기준을 설정하는 절차입니다.
[`homing_state`](07_cpp_api_reference/types_state.md#homingstate-열거형) 필드가 `Succeeded`가 되기 전에는
[`set_command()`](07_cpp_api_reference/hand.md#handset_command) 함수가 제어 명령을 거부하고 `false`를 반환합니다.

### 3.1 기본 동작

호밍은 다음 함수 2개로 시작합니다.

- [`home()`](07_cpp_api_reference/hand.md#handhome) 함수: `Connected` 상태에서 호출하면 호밍 완료 후 `Running` 상태가
  됩니다.
- [`run()`](07_cpp_api_reference/hand.md#handrun) 함수: `auto_home` 필드가 `true`(기본값)이면 `run()` 함수가 호밍을
  진행합니다.

[`connect()`](07_cpp_api_reference/hand.md#handconnect) 뒤와 `Faulted` 상태에서의
[`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) 뒤에는 `homing_state` 값이 `NotRun`이므로 호밍을 다시
해야 합니다.

`home()` 함수는 호밍이 성공하거나 실패할 때까지 최대 22 s 동안 반환하지 않습니다(blocking). 호밍은 다음 6단계로
진행됩니다.
단계 이름은 실패 메시지(E504)에 나오는 이름과 같습니다.

| 단계 | 시간 |
|---|---|
| `(1/6) Enable` | 최대 4 s |
| `(2/6) Disable` | 최대 4 s |
| `(3/6) ReEnable` | 최대 4 s |
| `(4/6) PushToHardStop` | 4 s |
| `(5/6) SwitchToHomingMode` | 2 s |
| `(6/6) SetHome` | 최대 4 s |

호밍이 성공하면 `homing_state` 값이 `Succeeded`가 되고 SDK가 log에 `homing complete`를 남깁니다. 실패하면
`homing_state` 값이 `Failed`가 되고 예외를 던집니다([13.6 E5xx 액추에이터](13_error_messages.md#6-e5xx-액추에이터)).

> [!WARNING]
> 손가락이 완전히 펴지지 못하게 막혀 있으면 SDK가 막힌 지점을 hard stop으로 인식해, 기준이 어긋난 채
> `homing_state` 값이 `Succeeded`가 됩니다. 호밍 전에 주변을 비우고 완료까지 접촉하지 마십시오.

### 3.2 비동기 실행

호밍을 기다리는 동안에도 애플리케이션 루프를 계속 실행하려면 `home()` 함수를 `std::async` 함수로 다른 스레드에서
실행합니다.

- `Hand` 객체는 복사할 수 없으므로 참조(`[&hand]`)로 캡처합니다.
- `home()` 함수가 던진 예외는 `homing.get()`에서 다시 던져집니다. `homing.get()`은 상태 전이 함수를 호출하는 `try`
  블록 안에서 호출합니다.
- `get()` 함수를 호출하지 않으면 호밍이 실패해도 `home()` 함수가 던진 예외를 처리할 수 없습니다.
- `get()` 함수를 호출한 뒤에는 `homing.valid()`가 `false`이므로 `get()` 함수를 다시 호출하지 않습니다.
- 호밍이 끝나기 전에 호출한 `set_command()` 함수는 명령을 거부하고 `false`를 반환합니다.

다음은 애플리케이션 루프를 멈추지 않고 호밍을 실행하는 예입니다.

```cpp
ah2::JointPositionCommand command(hand.get_description());   // 호밍 뒤에 따를 명령

try {
  hand.connect();

  auto homing = std::async(std::launch::async, [&hand] { hand.home(); });
  while (running) {
    // 호밍이 끝났는지 기다리지 않고 확인합니다
    if (homing.valid() && homing.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
      homing.get();  // home() 함수가 던진 예외를 get() 함수가 다시 던집니다
    }
    hand.set_command(command);  // 호밍이 끝나기 전에는 false를 반환합니다
    // 나머지 처리는 호밍 중에도 그대로 실행됩니다
    // 조건에 따라 호밍을 중단하려면 hand.stop()을 호출합니다
  }
} catch (const ah2::Exception& error) {
  std::cerr << error.what() << '\n';
}
```

> [!TIP]
> 3장의 내용은 다음 예제로 확인할 수 있습니다.
>
> - [`04_homing.cpp`](../../cpp/examples/04_homing.cpp): 호밍 전후의 엔코더 카운트를 출력하고, 이후
>   `Ctrl-C`를 입력받을 때까지 엔코더 카운트를 갱신해 출력합니다.

## 4. 제어 설정

max effort, controller 설정, 동작 범위 clamp 방식은 lifecycle과 관계없이 설정할 수 있고,
[`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect)·
[`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) 뒤에도 유지됩니다.

### 4.1 Max effort 설정

max effort는 액추에이터 effort의 상한입니다. 단위는 정격 전류(400 mA)의 0.1%, 기본값은 `1000`(400 mA)이고,
0~2000 밖의 값은 `0` 또는 `2000`으로 제한해 적용합니다.

상한은 [`set_max_effort()`](07_cpp_api_reference/hand.md#handset_max_effort) 함수로 설정합니다. 액추에이터
전체에 같은 값을 적용하려면 `double` 하나를 전달합니다. 다음은 모든 액추에이터에 `1000`을 적용하는 예입니다.

```cpp
hand.set_max_effort(1000.0);
```

액추에이터마다 다르게 적용하려면 길이가 `actuator_count`인 `std::vector<double>`을 전달합니다. 액추에이터
순서는 [1.2 관절과 액추에이터](01_specification.md#2-관절과-액추에이터)에 있습니다. 다음은 엄지 액추에이터에 `1000`,
나머지 액추에이터에 `800`을 적용하는 예입니다.

```cpp
std::vector<double> max_effort = {
    1000, 1000, 1000, 1000,   // thumb   a0 a1 a2 a3
     800,  800,  800,         // index   a1 a2 a3
     800,  800,  800,         // middle
     800,  800,  800,         // ring
     800,  800,  800};        // baby
hand.set_max_effort(max_effort);
```

다음 경우에 `set_max_effort()` 함수는 요청을 거부하고 `false`를 반환합니다.

- 값에 NaN 또는 Inf가 있는 경우
- vector의 길이가 `actuator_count` 필드 값과 다른 경우

적용 중인 값은 [`get_max_effort()`](07_cpp_api_reference/hand.md#handget_max_effort) 함수로 확인합니다.

### 4.2 Controller 설정

controller 설정은 [`JointPositionConfig`](07_cpp_api_reference/types_config.md#jointpositionconfig-구조체)나
[`JointImpedanceConfig`](07_cpp_api_reference/types_config.md#jointimpedanceconfig-구조체) 구조체를
[`set_controller_config()`](07_cpp_api_reference/hand.md#handset_controller_config) 함수에 전달해 변경합니다. 변경한 설정은 다음
주기부터 적용됩니다.

#### 4.2.1 Joint position controller

joint position controller는 `JointPositionCommand` 명령을 처리하는 controller이며, 관절 각도를 위치
제어합니다. `JointPositionConfig` 구조체로 저역 통과 필터와 deadband를 설정합니다.

다음은 기본값으로 설정하는 예입니다.

```cpp
ah2::JointPositionConfig position;
position.filter_enabled = true;
position.cutoff_freq    = 10.0;      // Hz
position.deadband       = 0.000873;  // rad
hand.set_controller_config(position);
```

| 필드 | 타입 | 기본값 | 설명 |
|---|---|---|---|
| `filter_enabled` | `bool` | `true` | 필터 사용 여부<br>`false`면 저역 통과 필터와 deadband를 모두 생략 |
| `cutoff_freq` | `double` | `10.0` | 저역 통과 필터의 차단 주파수 [Hz]<br>차단 주파수보다 높은 주파수 성분을 감쇠<br>`0`이면 생략 |
| `deadband` | `double` | `0.000873` | 명령 값을 적용하는 최소 변화폭 [rad]<br>직전에 적용한 값과의 차이가 최소 변화폭보다 작은 명령 값은 무시<br>`0`이면 생략 |

`cutoff_freq`·`deadband` 필드 값이 NaN 또는 Inf이거나 음수이면 `set_controller_config()` 함수는 요청을 거부하고
`false`를 반환합니다.

적용 중인 값은 [`get_joint_position_config()`](07_cpp_api_reference/hand.md#handget_joint_position_config) 함수로 확인합니다.

#### 4.2.2 Joint impedance controller

joint impedance controller는 `JointImpedanceCommand` 명령을 처리하는 controller이며, 관절 각도를 설정된
강성에 따라 전류 제어합니다. `JointImpedanceConfig` 구조체로 강성과 저역 통과 필터를 설정합니다.

`JointImpedanceConfig` 객체는 생성자에 [`HandDescription`](07_cpp_api_reference/types_description.md#handdescription-구조체)
구조체를 전달해 만듭니다. `stiffness` 필드의 값은 능동 관절(active joint) 순서로 나열하며, 능동 관절 순서는
[1.2 관절과 액추에이터](01_specification.md#2-관절과-액추에이터)에 있습니다.

다음은 모든 손가락의 j2를 `0.6`으로, 나머지 능동 관절을 기본값 `0.8`로 설정하는 예입니다.

```cpp
ah2::JointImpedanceConfig impedance(hand.get_description());
impedance.stiffness = {
    0.8, 0.8, 0.6, 0.8,   // thumb   j0 j1 j2 j3
    0.8, 0.6, 0.8,        // index   j1 j2 j3
    0.8, 0.6, 0.8,        // middle
    0.8, 0.6, 0.8,        // ring
    0.8, 0.6, 0.8};       // baby
hand.set_controller_config(impedance);
```

| 필드 | 타입 | 기본값 | 설명 |
|---|---|---|---|
| `stiffness` | `std::vector<double>` | 모두 `0.8` | 능동 관절마다의 강성<br>범위: 0~1 (`1`이 관절의 최대 강성)<br>길이: `active_joint_count` |
| `filter_enabled` | `bool` | `true` | 필터 사용 여부<br>`false`면 저역 통과 필터를 생략 |
| `cutoff_freq` | `double` | `10.0` | 저역 통과 필터의 차단 주파수 [Hz]<br>차단 주파수보다 높은 주파수 성분을 감쇠<br>`0`이면 생략 |

다음 경우에 `set_controller_config()` 함수는 요청을 거부하고 `false`를 반환합니다.

- `stiffness` 필드의 길이가 `active_joint_count` 필드 값과 다른 경우
- `stiffness` 필드에 NaN 또는 Inf, 0~1 밖의 값이 있는 경우
- `cutoff_freq` 필드 값이 NaN 또는 Inf이거나 음수인 경우

적용 중인 값은 [`get_joint_impedance_config()`](07_cpp_api_reference/hand.md#handget_joint_impedance_config) 함수로
확인합니다.

### 4.3 동작 범위 clamp 설정

동작 범위 clamp 방식은 [`set_command()`](07_cpp_api_reference/hand.md#handset_command) 함수가 관절 명령의 `target` 필드를
손가락별 동작 범위 안으로 투영하는 방식입니다.
[`set_workspace_clamp()`](07_cpp_api_reference/hand.md#handset_workspace_clamp) 함수에
[`WorkspaceClamp`](07_cpp_api_reference/types_config.md#workspaceclamp-열거형) 값을 전달해 설정합니다.

- `Nearest`(기본값): 경계에서 가장 가까운 점으로 투영합니다. 굴곡과 외전이 함께 바뀔 수 있습니다
- `PreserveFlexion`: 굴곡 명령은 그대로 두고 외전만 줄입니다

손가락별 동작 범위와 방식마다 투영하는 점의 계산식은 [12. 관절 동작 범위](12_workspace_limits.md)에 있습니다.

다음은 `PreserveFlexion`으로 설정하는 예입니다.

```cpp
hand.set_workspace_clamp(ah2::WorkspaceClamp::PreserveFlexion);
```

변경한 방식은 다음 `set_command()` 호출부터 적용됩니다. 이미 전달한 명령의 `target` 필드는 다시 투영하지 않습니다.

`WorkspaceClamp` 열거형에 정의되지 않은 값을 전달하면 `set_workspace_clamp()` 함수는 요청을 거부하고 `false`를 반환합니다.

적용 중인 방식은 [`get_workspace_clamp()`](07_cpp_api_reference/hand.md#handget_workspace_clamp) 함수로 확인합니다.

> [!TIP]
> 4장의 내용은 다음 예제로 확인할 수 있습니다. controller 설정은 [`09_joint_position.cpp`](../../cpp/examples/09_joint_position.cpp)와
> [`10_joint_impedance.cpp`](../../cpp/examples/10_joint_impedance.cpp) 예제의 앞부분에 있습니다.
>
> - [`05_max_effort.cpp`](../../cpp/examples/05_max_effort.cpp): 모든 액추에이터에 같은 상한을 설정한 뒤
>   [6.4.1 Max effort 설정](#41-max-effort-설정)의 액추에이터별 상한으로 바꿉니다.
>   [6.5.1.1 Joint position](#511-joint-position)의 예시
>   값을 한 번 전달하고 `Ctrl-C`를 입력받을 때까지 유지하며, 측정 전류와 상한을 함께 출력합니다. 손가락을 잡으면 측정
>   전류가 상한까지 올라갑니다.

## 5. 명령

### 5.1 명령 타입

명령은 다음 표의 구조체 5개 중 하나로 만들어 [`set_command()`](07_cpp_api_reference/hand.md#handset_command)
함수에 전달하며, 전달한 명령에 따라 로봇 핸드가 움직입니다.

| 명령 구조체 | 입력 | 액추에이터로 송신하는 값 |
|---|---|---|
| [`JointPositionCommand`](07_cpp_api_reference/types_command.md#jointpositioncommand-구조체) | joint position [rad] | actuator position |
| [`JointImpedanceCommand`](07_cpp_api_reference/types_command.md#jointimpedancecommand-구조체) | joint position [rad] | actuator effort |
| [`ActuatorPositionCommand`](07_cpp_api_reference/types_command.md#actuatorpositioncommand-구조체) | actuator position [엔코더 카운트] | actuator position |
| [`ActuatorEffortCommand`](07_cpp_api_reference/types_command.md#actuatoreffortcommand-구조체) | actuator effort [정격 전류의 0.1%] | actuator effort |
| [`Idle`](07_cpp_api_reference/types_command.md#idle-구조체) | 없음 | actuator effort `0` |

`Idle`을 제외한 명령 4개는 생성자에
[`HandDescription`](07_cpp_api_reference/types_description.md#handdescription-구조체) 구조체를 전달해 만듭니다.
생성자는 `target` 필드의 길이를 다음 표의 `HandDescription` 구조체 필드 값으로 맞춥니다.

| 명령 구조체 | `target` 필드의 길이 | `target` 필드의 순서 |
|---|---|---|
| `JointPositionCommand`<br>`JointImpedanceCommand` | `active_joint_count` | [1.2.2 능동 관절](01_specification.md#22-능동-관절) |
| `ActuatorPositionCommand`<br>`ActuatorEffortCommand` | `actuator_count` | [1.2.3 액추에이터](01_specification.md#23-액추에이터) |

같은 인덱스의 관절과 액추에이터는 서로 대응하지 않습니다. 변환은 [6.6 Kinematics](#6-kinematics)에 있습니다.

> [!NOTE]
> 모든 명령의 effort는 [max effort](#41-max-effort-설정) 이하로 제한됩니다.

#### 5.1.1 Joint position

`JointPositionCommand` 명령은 능동 관절(active joint)마다 관절 각도를 입력받습니다. `target` 필드의 단위는 rad이고,
joint position controller가 처리합니다. controller 설정은 [6.4.2.1 Joint position controller](#421-joint-position-controller)에 있습니다.
다음은 관절 각도를 입력하는 예입니다.

```cpp
ah2::JointPositionCommand joint_position(hand.get_description());
joint_position.target = {
    1.5708, 0.0,    0.0,    1.2217,  // thumb   j0 j1 j2 j3
   -0.2618, 0.0,    0.0,             // index   j1 j2 j3
    0.2618, 0.0,    0.0,             // middle
    0.0,    1.5708, 1.3963,          // ring
    0.0,    1.5708, 1.3963};         // baby
hand.set_command(joint_position);
```

예시 값의 검지 j1과 중지 j1은 동작 범위 밖에 있으므로, SDK가 동작 범위 안으로 투영한 뒤 송신합니다.

#### 5.1.2 Joint impedance

`JointImpedanceCommand` 명령은 능동 관절마다 관절 각도를 입력받습니다. `target` 필드의 단위는 rad이고,
joint impedance controller가 처리합니다. controller 설정은 [6.4.2.2 Joint impedance controller](#422-joint-impedance-controller)에 있습니다.
다음은 관절 각도를 입력하는 예입니다.

```cpp
ah2::JointImpedanceCommand joint_impedance(hand.get_description());
joint_impedance.target = {
    1.5708, 0.0,    0.0,    1.2217,  // thumb   j0 j1 j2 j3
   -0.2618, 0.0,    0.0,             // index   j1 j2 j3
    0.2618, 0.0,    0.0,             // middle
    0.0,    1.5708, 1.3963,          // ring
    0.0,    1.5708, 1.3963};         // baby
hand.set_command(joint_impedance);
```

#### 5.1.3 Actuator position

`ActuatorPositionCommand` 명령은 액추에이터마다 위치를 입력받습니다. `target` 필드의 단위는 엔코더 카운트이고, controller를
거치지 않고 액추에이터로 송신됩니다. `1000`보다 작은 값은 `1000`으로 송신됩니다. 다음은 액추에이터마다 위치를 입력하는
예입니다.

```cpp
ah2::ActuatorPositionCommand actuator_position(hand.get_description());
actuator_position.target = {
    257540, 1000,   1000,  167620,  // thumb   a0 a1 a2 a3
    1000,   21524,  1000,           // index   a1 a2 a3
    21524,  1000,   1000,           // middle
    219255, 219255, 146365,         // ring
    219255, 219255, 146365};        // baby
hand.set_command(actuator_position);
```

#### 5.1.4 Actuator effort

`ActuatorEffortCommand` 명령은 액추에이터마다 effort를 입력받습니다. `target` 필드의 단위는 정격 전류의 0.1%이고,
controller를 거치지 않고 액추에이터로 송신됩니다. 다음은 모든 액추에이터에 effort `300`을 입력하는 예입니다.

```cpp
ah2::ActuatorEffortCommand actuator_effort(hand.get_description());
actuator_effort.target = {
    300, 300, 300, 300,   // thumb   a0 a1 a2 a3
    300, 300, 300,        // index   a1 a2 a3
    300, 300, 300,        // middle
    300, 300, 300,        // ring
    300, 300, 300};       // baby
hand.set_command(actuator_effort);
```

#### 5.1.5 Idle

`Idle` 명령은 `Running` 상태를 유지한 채 모든 액추에이터에 effort `0`을 송신합니다. 호출은 다음 한 줄입니다.

```cpp
hand.set_command(ah2::Idle{});
```

### 5.2 검사와 clamp

`set_command()` 함수는 길이 검사 → 상태 검사(lifecycle, 호밍) → 값 검사(NaN, Inf) →
동작 범위 투영(관절 명령)을 차례로 수행하고 `true`를 반환합니다. 로봇 핸드는 다음 주기부터 전달한 명령으로
제어됩니다.

검사를 통과하지 못하면 `set_command()` 함수는 명령을 거부하고 `false`를 반환합니다. SDK는 거부한 명령을
송신하지 않고 **직전 명령을 계속 송신합니다.** SDK는 거부 사유를 log에 남깁니다([6.9.2 거부](#92-거부)).

다음은 `set_command()` 함수의 반환값으로 거부를 확인하는 예입니다.

```cpp
ah2::JointPositionCommand joint_position(hand.get_description());
joint_position.target = {
    1.5708, 0.0,    0.0,    1.2217,  // thumb   j0 j1 j2 j3
   -0.2618, 0.0,    0.0,             // index   j1 j2 j3
    0.2618, 0.0,    0.0,             // middle
    0.0,    1.5708, 1.3963,          // ring
    0.0,    1.5708, 1.3963};         // baby
if (!hand.set_command(joint_position)) {
  // SDK가 직전 명령을 계속 송신합니다. 거부 사유는 SDK log에 있습니다
}
```

#### 5.2.1 상태에 따른 거부

`set_command()` 함수는 `lifecycle` 필드가 `Running`이고
[`homing_state`](07_cpp_api_reference/types_state.md#homingstate-열거형) 필드가 `Succeeded`일 때 명령을 허용합니다.
조건을 만족하지 않으면 명령을 거부합니다.

| 상태 | error code |
|---|---|
| `lifecycle`이 `Disconnected` | E202 |
| `lifecycle`이 `Connected`. [`run()`](07_cpp_api_reference/hand.md#handrun) 함수가 enable을 확인하기 전 포함 | E204 |
| `lifecycle`이 `Running`이고 `homing_state`가 `Succeeded`가 아닌 상태 | E205 |
| `lifecycle`이 `Faulted` | `Faulted` 상태로 전환한 원인의 error code([6.9.3 Faulted 상태](#93-faulted-상태)) |

error code별 원인과 조치는 [13.3 E2xx 호출 순서](13_error_messages.md#3-e2xx-호출-순서)에 있습니다.

#### 5.2.2 값에 따른 거부

`target` 필드에 NaN이나 Inf가 있거나 `ActuatorPositionCommand` 구조체의 `target` 필드에 `int32` 범위 밖의 값이 있으면
`set_command()` 함수는 명령을 거부합니다.
[`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics-구조체) 구조체의 `rejected_command_count` 필드가 1 증가하고
SDK가 warning log를 남깁니다.

#### 5.2.3 동작 범위 clamp

값 검사를 통과한 관절 명령은 `target` 필드가 손가락별 동작 범위로 투영됩니다. 투영 방식은
[6.4.3 동작 범위 clamp 설정](#43-동작-범위-clamp-설정)에서 설정한 방식입니다.

범위 모델은 [12. 관절 동작 범위](12_workspace_limits.md)에 있습니다. 전달하기 전에 투영 결과를 확인하려면
[`clamp()`](07_cpp_api_reference/types_command.md#jointpositioncommandclamp) 함수를
`command.clamp(hand.get_description(), hand.get_workspace_clamp())`처럼 호출합니다.

> [!WARNING]
> SDK는 자가 충돌을 고려하지 않습니다. 동작 범위 안의 명령이면 손가락끼리 닿는 자세도 그대로 송신합니다.

### 5.3 명령 유지

명령을 전달하기 전, 명령을 전달한 뒤, `Running` 상태를 벗어난 뒤에 로봇 핸드는 다음과 같이 동작합니다.

| 시점 | 로봇 핸드의 동작 |
|---|---|
| `run()` 함수 뒤 | enable한 순간의 위치를 유지 |
| 호밍 뒤 | home 자세를 유지 |
| `set_command()` 함수가 `true`를 반환한 뒤 | 전달한 명령<br>다음 `set_command()` 호출이 `true`를 반환할 때까지 유지 |
| `Running` 상태를 벗어난 뒤 | 마지막 명령 삭제<br>`Running` 상태로 돌아오면 enable한 순간의 위치를 유지 |

`Running` 상태로 돌아온 뒤에는 명령을 다시 전달하십시오.

> [!TIP]
> 5장의 내용은 다음 예제로 확인할 수 있습니다. 각 예제는 [6.5.1 명령 타입](#51-명령-타입)의 예시 값을 한 번 전달하고
> `Ctrl-C`를 입력받을 때까지 유지합니다.
>
> - [`09_joint_position.cpp`](../../cpp/examples/09_joint_position.cpp): [6.4.2.1 Joint position controller](#421-joint-position-controller)의
>   예시 값으로 controller를 설정하고, 관절의 target과 측정 각도를 출력합니다.
> - [`10_joint_impedance.cpp`](../../cpp/examples/10_joint_impedance.cpp): [6.4.2.2 Joint impedance controller](#422-joint-impedance-controller)의
>   예시 값으로 controller를 설정하고, 관절의 target과 측정 각도, 액추에이터의 측정 전류를 출력합니다.
> - [`11_actuator_position.cpp`](../../cpp/examples/11_actuator_position.cpp): target이 controller를 거치지 않고
>   송신되는 것을 출력합니다.
> - [`12_actuator_effort.cpp`](../../cpp/examples/12_actuator_effort.cpp): 손가락이 막힐 때까지 굽혀지고, 액추에이터의
>   setpoint와 측정 전류를 출력합니다.

## 6. Kinematics

kinematics 함수는 관절 공간과 액추에이터 공간을 변환하는 함수이고, [`Hand`](07_cpp_api_reference/hand.md#hand-클래스) 객체
없이 호출합니다. 명령을 전달하기 전에 target을 확인하거나 기록한 엔코더 값을 나중에 관절 각도로 변환할
때 사용합니다.

### 6.1 변환 함수

변환 함수의 첫 인자에는 [`HandModel`](07_cpp_api_reference/types_description.md#handmodel-열거형) 열거형 값을 전달합니다.
입력과 출력의 길이는 첫 인자로 전달한 로봇 핸드 모델의
[`HandDescription`](07_cpp_api_reference/types_description.md#handdescription-구조체) 구조체 필드 값입니다.

| 함수 | 입력 | 입력 길이 | 출력 | 출력 길이 |
|---|---|---|---|---|
| [`fk_actuator_to_joint()`](07_cpp_api_reference/hand_kinematics.md#fk_actuator_to_joint-함수) | 엔코더 카운트 | `actuator_count` | rad | `joint_count` |
| [`ik_joint_to_actuator()`](07_cpp_api_reference/hand_kinematics.md#ik_joint_to_actuator-함수) | rad | `active_joint_count` | 엔코더 카운트 | `actuator_count` |

변환 함수는 결과를 마지막 인자인 `std::vector` 변수에 씁니다. 메모리를 새로 할당하지 않도록, 출력 인자의
`std::vector` 변수는 루프 밖에서 생성하고 루프 안에서 호출할 때마다 같은 변수를 전달하십시오.

다음은 능동 관절(active joint) 각도를 액추에이터 위치로 변환한 뒤 다시 관절 각도로 변환하는 예입니다.

```cpp
const ah2::HandModel hand_model = ah2::HandModel::Gen2;

// 능동 관절 각도 [rad], 길이 active_joint_count
const std::vector<double> active_joint = {
    1.5708, 0.0,    0.0,    1.2217,  // thumb   j0 j1 j2 j3
   -0.2618, 0.0,    0.0,             // index   j1 j2 j3
    0.2618, 0.0,    0.0,             // middle
    0.0,    1.5708, 1.3963,          // ring
    0.0,    1.5708, 1.3963};         // baby

std::vector<int>    encoder;   // ik 결과
std::vector<double> joints;    // fk 결과

ah2::ik_joint_to_actuator(hand_model, active_joint, encoder);   // encoder 길이 actuator_count
ah2::fk_actuator_to_joint(hand_model, encoder, joints);         // joints 길이 joint_count
```

[`HandState`](07_cpp_api_reference/types_state.md#handstate-구조체) 구조체의 `actuators.position_count` 필드 값을
`fk_actuator_to_joint()` 함수에 전달하면 같은 주기의 `joints.position_rad` 필드와 같은 결과를 얻습니다.

### 6.2 능동 관절과 수동 관절

능동 관절은 관절 명령의 `target` 필드에 각도를 입력하는 관절입니다. 수동 관절(passive joint)은 관절 명령에 포함되지 않고,
[`JointState`](07_cpp_api_reference/types_state.md#jointstate-구조체) 구조체에서 각도를 읽을 수만 있는 관절입니다.
`HandDescription` 구조체의 `active_joints` 필드는 각 능동 관절의 관절 인덱스 목록입니다. 다음은 forward kinematics
결과에서 능동 관절의 값을 읽어 명령을 만드는 예입니다.

```cpp
const ah2::HandModel hand_model = ah2::HandModel::Gen2;
const ah2::HandDescription& description = ah2::get_description(hand_model);
const std::vector<int> encoder(description.actuator_count, 1000);   // 기록한 엔코더 카운트

std::vector<double> joints;
ah2::fk_actuator_to_joint(hand_model, encoder, joints);

ah2::JointPositionCommand command(description);
for (std::size_t j = 0; j < description.active_joint_count; ++j) {
  command.target[j] = joints[description.active_joints[j]];
}
```

> [!WARNING]
> forward kinematics 결과를 명령의 `target` 필드에 대입할 때는 `active_joints` 필드의 관절 인덱스로 값을 읽으십시오.
> 처음부터 `active_joint_count` 필드 값만큼 복사하면 엄지 뒤 손가락부터 다른 관절에 값이 대입되어 로봇 핸드가 의도와 다른
> 자세로 움직입니다.

> [!TIP]
> 6장의 내용은 다음 예제로 확인할 수 있습니다.
>
> - [`13_kinematics.cpp`](../../cpp/examples/13_kinematics.cpp): target을 액추에이터 위치로 변환한 뒤 다시
>   관절 각도로 변환해 각 배열의 길이와 왕복 오차를 출력합니다. 변환 부분은 로봇 핸드 없이도 실행됩니다. 로봇 핸드가
>   연결되어 있으면 `joints.position_rad` 필드가 엔코더 카운트의 forward kinematics 결과와 같은 것을 `Ctrl-C`를 입력받을
>   때까지 출력합니다.

## 7. HandState

[`HandState`](07_cpp_api_reference/types_state.md#handstate-구조체) 구조체는 액추에이터, 관절, 촉각 센서, 명령의
상태를 포함하며, [`get_state()`](07_cpp_api_reference/hand.md#handget_state) 함수로 값을 읽습니다.

메모리를 새로 할당하지 않도록, `HandState` 객체는 루프 밖에서 생성하고 루프 안에서 매 주기 `get_state()` 함수에
전달하십시오. 다음은 `HandState` 객체를 만들고 매 주기 읽는 예입니다.

```cpp
ah2::HandState state(hand.get_description());   // 루프 밖에서 생성

while (running) {
  hand.get_state(state);
  // state의 필드를 읽습니다
}
```

| 필드 | 타입 | 설명 |
|---|---|---|
| `timestamp` | `std::int64_t` | `get_state()` 함수가 읽은 주기의 시각 [ns, `CLOCK_REALTIME`] |
| `actuators` | [`ActuatorState`](07_cpp_api_reference/types_state.md#actuatorstate-구조체) | 액추에이터마다 위치·속도·전류 |
| `joints` | [`JointState`](07_cpp_api_reference/types_state.md#jointstate-구조체) | 관절마다 각도·속도·추정 토크 |
| `tactile` | [`TactileState`](07_cpp_api_reference/types_state.md#tactilestate-클래스) | 촉각 센서 값 |
| `commanded` | [`CommandedState`](07_cpp_api_reference/types_state.md#commandedstate-구조체) | 이번 주기의 명령과 액추에이터에 송신한 값 |

`get_state()` 함수와 [`get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics) 함수는 각각 호출한 순간의
최신 값을 읽습니다. `get_state()`·`get_diagnostics()` 함수를 연달아 호출해도 두 호출 사이에 다음 주기가 시작되면 서로 다른 주기의 값을 읽습니다.

### 7.1 액추에이터와 관절

`actuators` 필드(`ActuatorState` 구조체)는 액추에이터별 측정값이고,
`joints` 필드(`JointState` 구조체)는 액추에이터 값을 kinematics로 관절
공간으로 변환한 값입니다. 배열 순서와 관절 위치 그림은 [1.2 관절과 액추에이터](01_specification.md#2-관절과-액추에이터)에
있습니다.

| 필드 | 타입 | 단위 | 길이 |
|---|---|---|---|
| `actuators.position_count` | `std::vector<std::int32_t>` | 엔코더 카운트 | `actuator_count` |
| `actuators.velocity_rpm` | `std::vector<std::int32_t>` | rpm | `actuator_count` |
| `actuators.current_mA` | `std::vector<std::int16_t>` | mA | `actuator_count` |
| `joints.position_rad` | `std::vector<double>` | rad | `joint_count` |
| `joints.velocity_rad_s` | `std::vector<double>` | rad/s | `joint_count` |
| `joints.effort_Nm` | `std::vector<double>` | N·m | `joint_count` |

다음은 액추에이터와 관절의 모든 필드를 이름과 함께 한 줄에 하나씩 출력하는 예입니다.

```cpp
const ah2::HandDescription& description = hand.get_description();
ah2::HandState state(description);

hand.get_state(state);

std::printf("%-16s %14s %12s %10s\n", "actuator", "position_count", "velocity_rpm", "current_mA");
for (std::size_t i = 0; i < description.actuator_count; ++i) {
  std::printf("%-16s %14d %12d %10d\n", description.actuator_names[i].c_str(),
              state.actuators.position_count[i], state.actuators.velocity_rpm[i],
              state.actuators.current_mA[i]);
}
std::printf("%-16s %12s %14s %9s\n", "joint", "position_rad", "velocity_rad_s", "effort_Nm");
for (std::size_t j = 0; j < description.joint_count; ++j) {
  std::printf("%-16s %12.3f %14.3f %9.3f\n", description.joint_names[j].c_str(),
              state.joints.position_rad[j], state.joints.velocity_rad_s[j], state.joints.effort_Nm[j]);
}
```

액추에이터와 관절마다 열 이름 줄이 먼저 출력되고, 열 이름 줄 아래에 액추에이터가 `actuator_count`줄, 관절이 `joint_count`줄
출력됩니다. 열 이름은 필드 이름이며 이름 끝에 단위가 있습니다. 다음은 출력의 일부이며 값은 예시입니다.

```text
actuator         position_count velocity_rpm current_mA
thumb_actuator0           10240            0         42
thumb_actuator1           -3584            0        -18
...
joint            position_rad velocity_rad_s effort_Nm
thumb_joint0            0.200          0.000     0.012
...
thumb_joint4            0.410          0.000       nan
...
```

> [!IMPORTANT]
> `joints.effort_Nm` 필드는 액추에이터 전류로 계산한 값입니다. 액추에이터의 손실과 마찰은 반영하지 않으므로 실제 관절
> 토크와 다를 수 있습니다. 수동 관절(passive joint)인 `joint4`에서는 NaN입니다.

### 7.2 TactileState

`state.tactile` 필드(`TactileState` 클래스)는 손가락과 손바닥의
taxel마다 센서에서 수신한 raw 값(`std::int32_t`, 단위 없음)입니다. taxel을 누르는 힘이 클수록 값이 커집니다.

#### 7.2.1 영역별 값

촉각 값은 촉각 영역별로 읽습니다. 촉각 영역은
[`TactileArea`](07_cpp_api_reference/types_description.md#tactilearea-열거형) 값
(`Thumb`·`Index`·`Middle`·`Ring`·`Baby`·`Palm`)으로 지정하고, 로봇 핸드 모델마다 제공하는 촉각 영역은
[`HandDescription`](07_cpp_api_reference/types_description.md#handdescription-구조체) 구조체의 `tactile_areas` 필드로
확인합니다. 다음은 `tactile_areas` 필드의 모든 촉각 영역을 영역
이름과 함께 출력하는 예입니다.

```cpp
const ah2::HandDescription& description = hand.get_description();
ah2::HandState state(description);
hand.get_state(state);

// 첫 줄: taxel이 가장 많은 영역까지의 인덱스
std::size_t max_taxels = 0;
for (ah2::TactileArea area : description.tactile_areas) {
  max_taxels = std::max(max_taxels, state.tactile[area].size());
}
std::printf("%-6s", "area");
for (std::size_t i = 0; i < max_taxels; ++i) {
  std::printf(" %6zu", i);
}
std::printf("\n");

for (ah2::TactileArea area : description.tactile_areas) {
  std::printf("%-6s", ah2::to_string(area));
  for (std::int32_t value : state.tactile[area]) {
    std::printf(" %6d", value);
  }
  std::printf("\n");
}
```

첫 줄에 taxel 인덱스가 출력되고, 첫 줄 아래에 촉각 영역 하나가 한 줄로 출력됩니다. 각 줄에는 영역의 taxel 값이 인덱스
순서대로 출력됩니다. 다음은 출력의 일부이며 값은 예시입니다.

```text
area        0      1      2      3      4      5 ...
Thumb     512    498    530    521    507    515 ...
Index     488    502   1840   2213    495    510 ...
...
Palm      530    519    524    508    511    527 ...
```

#### 7.2.2 Taxel 하나의 값

taxel 하나는 촉각 영역과 영역 안의 인덱스로 읽습니다. 다음은 검지 영역의 7번 taxel을 읽는 예입니다.

```cpp
const std::int32_t value = state.tactile[ah2::TactileArea::Index][7];   // 검지 영역의 7번 taxel
```

[1.3 촉각 센서](01_specification.md#3-촉각-센서)의 그림에 적힌 taxel 번호가 영역 안의 인덱스입니다.

#### 7.2.3 Bias 제거

촉각 raw 값에서 bias를 제거하려면 아무것도 닿지 않은 상태에서
[`set_tactile_bias()`](07_cpp_api_reference/hand.md#handset_tactile_bias) 함수를 호출합니다. 다음은 bias를
설정한 뒤 bias를 뺀 값과 설정된 bias를 읽는 예입니다.

```cpp
// 아무것도 로봇 핸드에 닿지 않은 상태에서 호출합니다
hand.set_tactile_bias();

// 다음 주기부터 적용되므로 10 ms 기다린 뒤 읽습니다
std::this_thread::sleep_for(std::chrono::milliseconds(10));
ah2::HandState state(hand.get_description());
hand.get_state(state);                                    // tactile 필드는 raw 값에서 bias를 뺀 값
const ah2::TactileState bias = hand.get_tactile_bias();   // 설정된 촉각 bias
```

- 다음 주기부터 `state.tactile` 필드는 taxel마다 raw 값에서 bias를 뺀 값이며, 음수일 수 있습니다.
- bias는 [`reset_tactile_bias()`](07_cpp_api_reference/hand.md#handreset_tactile_bias) 함수를 호출할 때까지 유지되고
  `disconnect()`·`clear_fault()` 뒤에도 남습니다.
- `set_tactile_bias()`·`reset_tactile_bias()` 함수는 `Connected`·`Running` 상태에서 요청을 허용하고 `true`를
  반환합니다. 그 밖의 상태에서는 요청을 거부하고 `false`를 반환합니다.

### 7.3 CommandedState

`commanded` 필드(`CommandedState` 구조체)는 이번 주기에 로봇 핸드를 제어하는 명령과
액추에이터에 송신한 값을 포함합니다.

| 필드 | 타입 | 설명 |
|---|---|---|
| `commanded.command_mode` | [`CommandMode`](07_cpp_api_reference/types_command.md#commandmode-열거형) | 명령 구조체의 종류<br>`Idle`·`JointPosition`·`JointImpedance`·`ActuatorPosition`·`ActuatorEffort` |
| `commanded.target` | `std::vector<double>` | 명령의 `target` 필드 값<br>관절 명령: 길이 `active_joint_count`, 능동 관절(active joint) 순서<br>액추에이터 명령: 길이 `actuator_count`, 액추에이터 순서<br>`Idle`: 길이 0 |
| `commanded.setpoint_mode` | [`SetpointMode`](07_cpp_api_reference/types_state.md#setpointmode-열거형) | `setpoint` 필드 값의 종류<br>`None`: 송신 값 없음<br>`ActuatorPosition`: 액추에이터 위치 [엔코더 카운트]<br>`ActuatorEffort`: 액추에이터 effort [정격 전류의 0.1%] |
| `commanded.setpoint` | `std::vector<double>` | SDK가 명령으로 계산해 액추에이터에 송신한 목표 값<br>길이: `actuator_count`<br>순서: 액추에이터 순서 |
| `commanded.source` | [`CommandSource`](07_cpp_api_reference/types_state.md#commandsource-열거형) | 이번 주기에 로봇 핸드를 제어하는 주체<br>`None`: 송신 값 없음(`Connected` 상태, stop을 송신하지 않는 `Faulted` 상태)<br>`Command`: `set_command()` 함수에 전달한 명령<br>`Internal`: SDK 자체 동작 |

`source` 필드 값이 `Command`가 아니면 `target`·`setpoint` 필드는 NaN입니다.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/command/command_flow_dark.svg">
  <img src="../assets/command/command_flow.svg" alt="명령 종류별로 거치는 controller와 액추에이터에 송신하는 값">
</picture>

> [!TIP]
> 7장의 내용은 다음 예제로 확인할 수 있습니다.
>
> - [`14_read_state.cpp`](../../cpp/examples/14_read_state.cpp): `run()` 함수를 호출하기 전의 `setpoint_mode`
>   필드를 출력한 뒤, [6.5.1.1 Joint position](#511-joint-position)의 예시 값을 한 번 전달하고 `Ctrl-C`를 입력받을
>   때까지 전달한 target, 적용된 target, 측정 값을 갱신해 출력합니다.
> - [`15_tactile.cpp`](../../cpp/examples/15_tactile.cpp): 접촉이 없는 상태에서 `set_tactile_bias()` 함수로
>   bias를 설정하고, 이후 bias와의 차이를 손가락과 손바닥 영역별로 갱신해 출력합니다. 토크를 걸지 않습니다.

## 8. Diagnostics

[`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics-구조체) 구조체는 로봇 핸드와 제어·통신 루프의 상태를
한 구조체에 모은 것이며, [`get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics) 함수로 값을 읽습니다.

메모리를 새로 할당하지 않도록, `Diagnostics` 객체는 루프 밖에서 생성하고 루프 안에서 `get_diagnostics()` 함수에
전달하십시오. 다음은 `Diagnostics` 객체를 생성하고 루프에서 `alert` 필드를 확인하는 예입니다.

```cpp
ah2::Diagnostics diagnostics(hand.get_description());   // 루프 밖에서 생성

while (running) {
  hand.get_diagnostics(diagnostics);
  if (diagnostics.alert != ah2::Alert::None) {
    std::cerr << ah2::to_string(diagnostics.alert) << ", error_code " << diagnostics.error_code << '\n';
  }
}
```

`Diagnostics` 구조체의 필드는 다음과 같습니다. `Running` 상태에서 제어·통신 루프가 정상적으로 동작하면 각 필드는 정상 값
열의 값을 가집니다.

| 필드 | 타입 | 설명 | 정상 값 |
|---|---|---|---|
| `alert` | [`Alert`](07_cpp_api_reference/types_diagnostics.md#alert-열거형) | 알림 수준 | `None` |
| `lifecycle` | [`HandLifecycle`](07_cpp_api_reference/types_state.md#handlifecycle-열거형) | 현재 lifecycle | `Running` |
| `homing_state` | [`HomingState`](07_cpp_api_reference/types_state.md#homingstate-열거형) | 호밍 진행 상황 | `Succeeded` |
| `error_code` | `std::uint16_t` | `Faulted` 상태로 전환한 원인의 error code | `0` |
| `actuator_health` | [`std::vector<ActuatorHealth>`](07_cpp_api_reference/types_diagnostics.md#actuatorhealth-구조체) | 액추에이터별 상태 | 모든 액추에이터의 `actuator_error_code`와 `issue`가 `None` |
| `comms_health` | [`CommsHealth`](07_cpp_api_reference/types_diagnostics.md#commshealth-구조체) | 데이터 종류별 수신·송신 상태와 주기 | `receive_status`와 `transmit_status`의 모든 값이 `Ok` |
| `loop_health` | [`LoopHealth`](07_cpp_api_reference/types_diagnostics.md#loophealth-구조체) | 제어·통신 루프의 주기와 처리 시간 | `period_ms` 2 ms 근처 |
| `rejected_command_count` | `std::uint64_t` | 값 검사에서 거부된 명령의 누적 개수 | 증가하지 않는 값 |

### 8.1 알림 수준

`alert` 필드는 다른 필드에서 감지한 문제의 알림 수준입니다. `alert` 필드 값이 `None`이 아니면 다음 표의 조건에 해당하는
필드에서 원인을 확인합니다. `Disconnected` 상태에서는 언제나 `None`입니다.

| 값 | 조건 |
|---|---|
| `Error` | `lifecycle`: `Faulted`<br>`transmit_status`: `Failed`<br>액추에이터 데이터의 `receive_status`: `Lost`·`Inactive`<br>`issue`: `None`이 아닌 액추에이터<br>`Running` 상태에서 `enabled`: `false`인 액추에이터 |
| `Warn` | `actuator_error_code`: `None`이 아닌 액추에이터<br>촉각 데이터의 `receive_status`: `Lost`·`Inactive`<br>`period_ms`: 3 ms 이상 |
| `None` | `Error`·`Warn` 조건에 하나도 해당하지 않는 경우 |

### 8.2 Lifecycle

`lifecycle` 필드는 [`get_lifecycle()`](07_cpp_api_reference/hand.md#handget_lifecycle) 함수가 반환하는 값과 같은 현재
lifecycle입니다. 상태별 의미와 전이는 [6.2 Lifecycle](#2-lifecycle)에 있습니다. `Faulted` 상태이면 원인을 `error_code`
필드로 확인합니다.

### 8.3 호밍 상태

`homing_state` 필드는 호밍 진행 상황입니다. 호밍 절차는 [6.3 호밍](#3-호밍)에 있습니다.

| 값 | 의미 |
|---|---|
| `NotRun` | 호밍을 수행하지 않은 상태. `connect()` 함수 호출 직후와 `Faulted` 상태에서 `clear_fault()` 함수를 호출한 뒤 |
| `InProgress` | 호밍 진행 중 |
| `Succeeded` | 호밍 완료<br>`lifecycle`이 `Running`이면 `set_command()` 함수가 명령을 허용하는 값 |
| `Failed` | 호밍 실패 |

### 8.4 Error code

`error_code` 필드는 로봇 핸드를 `Faulted` 상태로 전환한 원인의 error code이고, `Faulted` 상태가 아니면 `0`입니다. error
code별 원인과 조치는 [13. 오류 메시지와 조치](13_error_messages.md)에 있습니다. `error_code` 필드 값을
[`can_reconnect()`](07_cpp_api_reference/types_error.md#can_reconnect-함수) 함수에 전달하면 다시 시도해 복구할 수 있는
실패인지 판단합니다([6.9.1 예외](#91-예외)).

### 8.5 액추에이터 상태

`actuator_health` 필드는 `ActuatorHealth` 구조체의
vector이고, 원소는 액추에이터 순서이며 길이는 `actuator_count` 필드 값입니다.

#### 8.5.1 상태 값

| 필드 | 타입 | 설명 | 정상 값 |
|---|---|---|---|
| `enabled` | `bool` | 액추에이터가 enable된 상태인지 여부 | `Running` 상태: `true`<br>그 밖의 상태: `false` |
| `actuator_error_code` | [`ActuatorErrorCode`](07_cpp_api_reference/types_diagnostics.md#actuatorerrorcode-열거형) | 액추에이터가 현재 보고하는 오류 | `None` |
| `issue` | [`ActuatorIssue`](07_cpp_api_reference/types_diagnostics.md#actuatorissue-열거형) | SDK가 액추에이터별로 감지해 기록한 문제 | `None` |

다음은 문제가 있는 액추에이터를 출력하는 예입니다.

```cpp
const ah2::HandDescription& description = hand.get_description();
ah2::Diagnostics diagnostics(description);
hand.get_diagnostics(diagnostics);

std::printf("%-16s %-21s %s\n", "actuator", "issue", "actuator_error_code");
for (std::size_t i = 0; i < description.actuator_count; ++i) {
  const ah2::ActuatorHealth& actuator = diagnostics.actuator_health[i];
  if (actuator.issue != ah2::ActuatorIssue::None ||
      actuator.actuator_error_code != ah2::ActuatorErrorCode::None) {
    std::printf("%-16s %-21s %s\n", description.actuator_names[i].c_str(),
                ah2::to_string(actuator.issue), ah2::to_string(actuator.actuator_error_code));
  }
}
```

첫 줄에 열 이름이 출력되고, 첫 줄 아래에 `issue` 필드나 `actuator_error_code` 필드 값이 `None`이 아닌 액추에이터만 한 줄씩
출력됩니다. 다음은 액추에이터 2개에 문제가 있을 때의 출력 예입니다.

```text
actuator         issue                 actuator_error_code
thumb_actuator2  None                  OverCurrentError
middle_actuator3 NoResponse            None
```

#### 8.5.2 오류를 보고한 액추에이터

오류를 보고한 액추에이터에 대한 SDK의 동작은 다음과 같습니다.

- `actuator_error_code` 필드 값이 `None`이 아니거나 `enabled` 필드 값이 `false`인 액추에이터는 SDK가 다시 enable할
  때까지 명령을 따르지 않습니다. 나머지 액추에이터는 명령을 계속 따릅니다.
- 액추에이터가 다시 enable되지 않으면 로봇 핸드는 `Faulted` 상태로 전환합니다. 전환 조건은 `actuator_safety_policy`
  필드 값에 따라 다르며 [`SafetyPolicy`](07_cpp_api_reference/types_config.md#safetypolicy-열거형) 열거형에 있습니다.

`actuator_error_code` 값별 원인은 [13.9.1 액추에이터 error code](13_error_messages.md#91-액추에이터-error-code)에, `issue` 값이
기록되는 조건은 [13.9.2 액추에이터 issue](13_error_messages.md#92-액추에이터-issue)에 있습니다.

### 8.6 통신 상태

`comms_health` 필드(`CommsHealth` 구조체)는 데이터 종류별 수신·송신
상태와 주기를 포함합니다. 각 배열은 [`HandDescription`](07_cpp_api_reference/types_description.md#handdescription-구조체)
구조체의 `receive_names`·`transmit_names` 필드와 같은 순서입니다.

#### 8.6.1 상태 값

| 필드 | 타입 | 설명 | 정상 값 |
|---|---|---|---|
| `receive_status` | `std::vector<CommsStatus>` | 데이터 종류별 수신 상태 | `Ok` |
| `receive_interval_ms` | `std::vector<float>` | 데이터 종류별 수신 주기(ms) | 액추에이터 데이터: 2 ms 근처<br>촉각 데이터: 10 ms 근처 |
| `transmit_status` | `std::vector<CommsStatus>` | 명령 송신 상태 | `Ok` |
| `transmit_interval_ms` | `std::vector<float>` | 명령 송신 주기(ms) | 2 ms 근처 |

주기 값은 상태가 `Ok`일 때만 숫자이고, 그 밖의 상태에서는 NaN입니다. 상태 값은
[`CommsStatus`](07_cpp_api_reference/types_diagnostics.md#commsstatus-열거형) 열거형입니다.

| 값 | 수신 | 송신 |
|---|---|---|
| `Inactive` | 이번 연결에서 아직 한 번도 수신되지 않은 상태 | 명령을 송신하지 않는 상태 |
| `Ok` | 100 ms 안에 수신된 상태 | 100 ms 안에 송신된 상태 |
| `Lost` | 수신이 시작된 뒤 100 ms 넘게 수신되지 않은 상태 | - |
| `Failed` | - | 송신에 실패해 `Faulted` 상태가 된 상태 |

#### 8.6.2 통신 끊김

SDK는 액추에이터 데이터 수신, 촉각 데이터 수신, 명령 송신을 각각 감시합니다. 통신이 끊기면 SDK는 다음과 같이
동작합니다.

| 끊긴 통신 | 판정 기준 | SDK 동작 | `error_code` |
|---|---|---|---|
| 액추에이터 데이터 수신 | `position`·`velocity`·`current`: 100 ms 동안 수신 없음<br>`status`: 500 ms 동안 수신 없음 | `Faulted` 상태로 전환하고 송신 중단 | E403 |
| 명령 송신 | 송신 실패 | `Faulted` 상태로 전환하고 송신 중단 | E404 |
| 촉각 데이터 수신 | 100 ms 동안 수신 없음 | `tactile_safety_policy` 필드 값에 따라 다름<br>`LooseSafe`: warning log 기록<br>`Safe`: warning log 기록, `run()`·`home()` 함수 호출 실패<br>`StrictSafe`: `Connected` 상태에서는 warning log 기록, `run()`·`home()` 함수 호출 실패<br>`StrictSafe`: `Running` 상태에서는 stop을 송신하고 `Faulted` 상태로 전환 | E403 |

촉각 데이터 수신이 끊겼다가 다시 수신되면 SDK는 info log를 기록합니다. 끊김과 회복이 1 s 안에 반복되면 첫 끊김과 첫
회복만 기록하고, 그 뒤의 횟수는 1 s가 지난 뒤 warning log 한 줄로 기록합니다.

> [!WARNING]
> 액추에이터 데이터 수신이나 명령 송신이 끊기면 액추에이터는 stop 명령을 수신하지 못하므로 마지막으로 수신한 명령을
> 유지합니다.

수신 상태가 `Lost`인 데이터 종류의 값은 마지막으로 수신한 값으로 조회됩니다.

통신 끊김으로 `Faulted` 상태가 되면 `error_code` 필드 값은 E403이나 E404이고, 끊긴 데이터는 `comms_health` 필드에서
수신 상태가 `Lost`이거나 송신 상태가 `Failed`인 항목입니다. 다음은 `Faulted` 상태를 처리하는 코드에서 끊긴 데이터의
이름을 출력하는 예입니다.

```cpp
const ah2::HandDescription& description = hand.get_description();
ah2::Diagnostics diagnostics(description);
hand.get_diagnostics(diagnostics);

for (std::size_t i = 0; i < description.receive_names.size(); ++i) {
  if (diagnostics.comms_health.receive_status[i] == ah2::CommsStatus::Lost) {
    std::cerr << "receive lost: " << description.receive_names[i] << '\n';
  }
}
for (std::size_t i = 0; i < description.transmit_names.size(); ++i) {
  if (diagnostics.comms_health.transmit_status[i] == ah2::CommsStatus::Failed) {
    std::cerr << "transmit failed: " << description.transmit_names[i] << '\n';
  }
}
```

원인은 로봇 핸드의 전원, 케이블 연결, CAN interface 상태([4. CAN FD 설정](04_can_fd_setup.md))에서 찾습니다. 원인을
해결한 뒤 다시 제어하는 방법은 [6.9.3 Faulted 상태](#93-faulted-상태)에 있습니다.

### 8.7 제어·통신 루프 상태

`loop_health` 필드(`LoopHealth` 구조체)는 제어·통신 루프의 주기와 처리
시간을 포함합니다.

| 필드 | 타입 | 설명 | 정상 값 |
|---|---|---|---|
| `cycles` | `std::uint64_t` | 제어·통신 루프의 누적 실행 횟수 | 계속 증가하는 값 |
| `deadline_misses` | `std::uint64_t` | 제어·통신 루프 1회의 처리 시간이 제어·통신 주기(2 ms)를 초과한 횟수 | 증가하지 않는 값 |
| `period_ms` | `double` | 최근 1 s 동안 측정한 제어·통신 주기의 평균 | 2 ms 근처 |
| `compute_ms` | `double` | 마지막으로 실행한 제어·통신 루프 1회의 처리 시간 | 2 ms 미만 |

`period_ms` 값이 3 ms 이상이면 `alert` 필드 값이 `Warn`이 됩니다. `deadline_misses` 값이 계속 증가하면 실시간 커널
설정([3. 실시간 설정](03_real_time_kernel_setup.md))을 확인합니다.

### 8.8 거부된 명령 수

`rejected_command_count` 필드는 값 검사에서 거부된 `set_command()` 함수 호출의 누적 개수입니다. 검사 조건은
[6.5.2.2 값에 따른 거부](#522-값에-따른-거부)에 있습니다. 상태 때문에 거부된 호출([6.5.2.1 상태에 따른 거부](#521-상태에-따른-거부))은
`rejected_command_count` 값에 포함되지 않습니다.

> [!TIP]
> 8장의 내용은 다음 예제로 확인할 수 있습니다.
>
> - [`16_diagnostics.cpp`](../../cpp/examples/16_diagnostics.cpp): 진단 값만 읽어 출력하는
>   모니터 프로그램입니다. `alert`·`loop_health` 필드와 액추에이터의 `issue`·`actuator_error_code` 필드를 갱신해 출력합니다.

## 9. 오류 확인과 복구

SDK는 애플리케이션이 호출한 SDK 함수와 SDK 내부의 제어·통신 루프, 2곳에서 오류를 감지합니다. 애플리케이션은 감지된
오류를 다음 4가지로 확인합니다.

| 확인 수단 | 발생하는 경우 |
|---|---|
| 예외 | SDK 함수와 생성자의 호출 실패 |
| `false` 반환 | `set_*()`·[`reset_tactile_bias()`](07_cpp_api_reference/hand.md#handreset_tactile_bias) 함수의 요청 거부 |
| `lifecycle` 값 `Faulted` | 제어·통신 루프의 오류 감지 |
| log | `false`를 반환한 호출의 거부 사유, 제어·통신 루프가 감지한 사건 |

다음 그림은 SDK 함수와 제어·통신 루프에서 감지한 오류를 애플리케이션이 예외, `lifecycle` 값, log로 확인하는 경로입니다.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/error_handling/error_handling_dark.svg">
  <img src="../assets/error_handling/error_handling.svg" alt="오류가 시작되는 2곳에서 예외, lifecycle, log가 애플리케이션까지 가는 길">
</picture>

### 9.1 예외

SDK가 던지는 예외는 모두 애플리케이션이 호출한 SDK 함수와 생성자에서 발생하며, 예외 객체의 타입은
[`Exception`](07_cpp_api_reference/types_error.md#exception-클래스) 클래스입니다. 다음 함수와 생성자는 표에 적은 경우에
예외를 던집니다.

| 함수 | 예외를 던지는 경우 |
|---|---|
| [`connect()`](07_cpp_api_reference/hand.md#handconnect)<br>[`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect)<br>[`run()`](07_cpp_api_reference/hand.md#handrun)<br>[`stop()`](07_cpp_api_reference/hand.md#handstop)<br>[`home()`](07_cpp_api_reference/hand.md#handhome)<br>[`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) | 상태 전이에 실패한 경우 |
| [`HandConfig`](07_cpp_api_reference/types_config.md#handconfig-구조체) 생성자<br>[`HandManager::create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate)<br>[`get_description(HandModel)`](07_cpp_api_reference/types_description.md#get_description-함수) | 필드나 인자 값이 범위 밖인 경우(E101~E103) |
| [`fk_actuator_to_joint()`](07_cpp_api_reference/hand_kinematics.md#fk_actuator_to_joint-함수)<br>[`ik_joint_to_actuator()`](07_cpp_api_reference/hand_kinematics.md#ik_joint_to_actuator-함수) | 모델 값이 범위 밖인 경우(E103)<br>배열 길이가 다른 경우(E109) |
| [`JointPositionCommand::clamp()`](07_cpp_api_reference/types_command.md#jointpositioncommandclamp)<br>[`JointImpedanceCommand::clamp()`](07_cpp_api_reference/types_command.md#jointimpedancecommandclamp) | `target` 필드의 길이가 `active_joint_count` 값과 다른 경우(E109) |
| [`Taxels::operator[]`](07_cpp_api_reference/types_state.md#taxels-클래스) | `index` 인자가 `size()` 이상인 경우(E110) |
| `get_description()`을 제외한 `Hand` 클래스의 `get_*()` 조회 함수 | 파기된 `HandCore` 객체를 가리키는 `Hand` 객체에서 호출한 경우(E207)<br>SDK 내부에서 예상하지 못한 예외가 발생한 경우(E901) |

`Faulted` 상태에서 호출할 수 있는 상태 전이 함수는 `clear_fault()`·`disconnect()` 함수뿐입니다.

catch 블록에서는 `Exception` 객체의 다음 멤버 함수를 호출합니다. `Exception` 클래스는 `std::runtime_error`를
상속합니다.

| 값 | 멤버 함수 | 용도 |
|---|---|---|
| error code | `code()` | 실패 원인에 따라 처리를 나눌 때 사용<br>error code별 원인과 조치: [13. 오류 메시지와 조치](13_error_messages.md) |
| 오류 메시지 | `what()` | 애플리케이션 log에 기록 |

다음은 `connect()` 함수를 호출하기 전에 `run()` 함수를 호출해 발생한 예외를 `code()` 함수의 반환값으로 구분해 처리하는
예입니다. error code는 [`error_code`](07_cpp_api_reference/types_error.md#error_code-네임스페이스) 네임스페이스의 상수와
비교합니다.

```cpp
try {
  hand.run();
} catch (const ah2::Exception& error) {
  std::cerr << error.what() << '\n';
  if (error.code() == ah2::error_code::kNotConnected) {
    hand.connect();   // 연결되지 않아 예외를 던졌으므로 연결한 뒤 run() 함수를 다시 호출합니다
    hand.run();
  }
}
```

`connect()` 함수 호출 전에 `run()` 함수를 호출하면 `what()` 함수는 다음 문자열을 반환합니다.

```text
[left] [E202] cannot run hand: not connected
```

같은 호출을 다시 시도해 복구할 수 있는 실패인지는 `ah2` 네임스페이스의
[`can_reconnect()`](07_cpp_api_reference/types_error.md#can_reconnect-함수) 함수에 예외 객체나 error code를 전달해
판단합니다. 반환값과 error code에 따른 조치는 다음과 같습니다.

| `can_reconnect()` | error code | 조치 |
|---|---|---|
| `true` | E3xx, E401, E403, E404 | 케이블, 전원, CAN interface를 확인해 원인을 해결한 뒤 다시 연결<br>`Disconnected` 상태: `connect()` 함수<br>`Connected` 상태: `run()` 함수<br>`Faulted` 상태: `clear_fault()` 함수 |
| `false` | E1xx, E2xx | 애플리케이션 코드의 인자 값, `HandConfig` 필드 값, 호출 순서 수정 |
| `false` | E402, E5xx | [13. 오류 메시지와 조치](13_error_messages.md)의 조치를 수행한 뒤 `clear_fault()` 함수로 복구 |
| `false` | E6xx, E9xx | SDK 내부 오류이므로 문의 |

`can_reconnect()` 함수는 error code만으로 판단합니다. 다시 연결에 성공했는지는 `connect()` 함수나 `clear_fault()`
함수가 예외를 던지는지로 확인합니다. `connect()` 함수가 예외를 던지면 lifecycle은 `Disconnected`이고,
`clear_fault()` 함수가 예외를 던지면 호출 전 lifecycle이 유지됩니다.

### 9.2 거부

다음 함수는 요청을 거부하면 `false`를 반환하고, SDK가 거부 사유를 log에 남깁니다.

- [`set_command()`](07_cpp_api_reference/hand.md#handset_command)
- [`set_max_effort()`](07_cpp_api_reference/hand.md#handset_max_effort)
- [`set_controller_config()`](07_cpp_api_reference/hand.md#handset_controller_config)
- [`set_workspace_clamp()`](07_cpp_api_reference/hand.md#handset_workspace_clamp)
- [`set_tactile_bias()`](07_cpp_api_reference/hand.md#handset_tactile_bias)
- `reset_tactile_bias()`

`Faulted` 상태에서는 `set_command()`·`set_tactile_bias()`·`reset_tactile_bias()` 함수가 요청을 거부합니다.
`set_max_effort()`·`set_controller_config()`·`set_workspace_clamp()` 함수는 `Faulted` 상태에서도 요청을 허용합니다.

다음은 거부된 호출에 대해 SDK가 남긴 log의 예입니다.

```text
[left] [E205] cannot set command: not homed
[left] [E107] cannot set controller config: joint impedance stiffness must be finite and in [0, 1]
```

### 9.3 Faulted 상태

제어·통신 루프는 오류를 감지하면 `Faulted` 상태로 전환합니다. 원인별 error code는
[13.1.3 Faulted에서 거부된 호출](13_error_messages.md#13-faulted에서-거부된-호출)에 있고, 로봇 핸드가 `Faulted`
상태로 전환된 원인의 error code는 [`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics-구조체) 구조체의
`error_code` 필드에 있습니다.

SDK 함수를 호출하지 않는 동안 발생한 `Faulted` 상태 전환은
[`get_lifecycle()`](07_cpp_api_reference/hand.md#handget_lifecycle) 함수를 주기적으로 호출해 확인하십시오.

`Faulted` 상태에서 다시 제어하려면 다음 순서를 따릅니다.

1. `error_code` 필드 값으로 [13. 오류 메시지와 조치](13_error_messages.md)에서 조치를 확인합니다. 조치가
   `clear_fault()` 함수 호출뿐이면 2단계로 넘어갑니다.
2. `clear_fault()` 함수를 호출합니다. 성공하면 `Connected` 상태입니다.
3. `run()` 함수를 호출합니다. `auto_home` 필드가 `false`이면 `home()` 함수도 호출해야 명령이 허용됩니다.

다음은 2단계와 3단계를 호출하는 예입니다.

```cpp
hand.clear_fault();   // 성공하면 Connected
hand.run();           // auto_home=true이면 run() 함수가 호밍까지 마치고 반환합니다
```

- `Faulted` 상태에서 호출한 `clear_fault()` 함수가 실패하면 실패의 error code가 새 `error_code` 값이 되고 `Faulted` 상태로
  남습니다. `homing_state` 필드 값은 실패가 E3xx이면 `clear_fault()` 함수 호출 전의 값이고, 그 밖의 실패이면
  `NotRun`입니다. 원인을 해결한 뒤 다시 호출하십시오.
- SDK는 `Faulted` 상태를 스스로 해제하지 않습니다. 자동으로 다시 시도하려면 애플리케이션이 `error_code` 필드를
  `can_reconnect()` 함수에 전달해 판단하고 `clear_fault()` 함수를 호출합니다.
- `max_effort` 값, controller 설정, 촉각 bias는 유지됩니다.

`Connected` 상태에서 호출한 `clear_fault()` 함수는 연결을 유지한 채 액추에이터 오류만 해제하고, `homing_state` 필드는
바꾸지 않습니다. `run()` 함수가 E502 예외를 던지면 `Connected` 상태에서 `clear_fault()` 함수를 호출해 액추에이터 오류를
해제합니다.

### 9.4 Log

SDK는 `false`를 반환한 호출의 거부 사유와 제어·통신 루프가 감지한 사건을 log에 남깁니다. SDK가 던진 예외는 log에
남지 않으므로, 예외의 `what()` 문자열은 애플리케이션이 log에 남깁니다. log는 다음 3곳의 sink로 출력됩니다.

| Sink | 설정 함수 | 출력되는 곳 |
|---|---|---|
| 콘솔 | [`set_log_level()`](07_cpp_api_reference/logging.md#set_log_level-함수) | 터미널(`stderr`) |
| 파일 | [`set_log_directory()`](07_cpp_api_reference/logging.md#set_log_directory-함수) | log 파일<br>기본 폴더: `~/.aidin_hand/log` |
| 콜백 | [`set_log_callback()`](07_cpp_api_reference/logging.md#set_log_callback-함수) | 애플리케이션의 콜백 |

애플리케이션 logger로 log를 출력하려면 `set_log_callback()` 함수로 콜백을 설정합니다. sink별 설정과 log의 형식은
[8. C++ 로깅](08_cpp_logging.md)에 있습니다.

### 9.5 복구

복구(`Running` 상태 도달)는 호출이 실패했거나 `Faulted` 상태로 전환된 뒤 상태 전이 함수를 다시 호출하는
과정입니다. `auto_home` 필드가 `false`이면 `Running` 상태에 도달한 뒤 `home()` 함수도 호출해야 명령이 허용됩니다.

#### 9.5.1 Lifecycle별 다음 호출

복구할 때는 `get_lifecycle()` 함수가 반환하는 값에 따라 다음 함수를 호출합니다. 성공·실패 열은 호출한 뒤의
lifecycle입니다.

| 현재 lifecycle | 다음 호출 | 성공 | 실패 |
|---|---|---|---|
| `Faulted` | `clear_fault()`([6.9.3 Faulted 상태](#93-faulted-상태)의 순서) | `Connected` | `Faulted`. 실패의 error code가 새 원인 |
| `Disconnected` | `connect()` | `Connected` | `Disconnected` |
| `Connected` | `run()` | `Running` | `Connected`<br>stop 확인이 수신되지 않으면 `Faulted` |
| `Running` | 없음. 복구 완료 | - | - |

상태 전이 함수는 전이를 확인하면 반환하고, 제한 시간 안에 확인하지 못하면 예외를 던집니다. 함수별 제한 시간은
[6.2.2 상태 전이 호출](#22-상태-전이-호출)의 제한 시간 열에 있습니다. 상태 전이 함수를 호출하는 동안에는 애플리케이션
루프가 다음 주기로 넘어가지 않습니다.

#### 9.5.2 복구 결정

SDK는 `Faulted` 상태를 스스로 해제하지 않습니다. 복구를 시작할지 결정하는 주체에 따라 애플리케이션 구성은 다음
3가지입니다.

| 복구 결정 | 동작 | 예제 |
|---|---|---|
| 애플리케이션이 자동으로 결정 | `can_reconnect()` 함수가 `true`: 다음 주기에 [6.9.5.1 Lifecycle별 다음 호출](#951-lifecycle별-다음-호출) 표의 함수부터 다시 호출<br>`can_reconnect()` 함수가 `false`: 애플리케이션 루프 종료 | [`17_fault_recovery.cpp`](../../cpp/examples/17_fault_recovery.cpp)<br>[`18_self_managed.cpp`](../../cpp/examples/18_self_managed.cpp) |
| 사람이나 상위 프로그램이 결정 | lifecycle과 error code를 상위 프로그램으로 송신<br>외부 요청 1개마다 상태 전이 함수 1개 호출 | [`19_external_server.cpp`](../../cpp/examples/19_external_server.cpp)<br>[`19_external_client.cpp`](../../cpp/examples/19_external_client.cpp) |
| 다시 시도하지 않는 애플리케이션 | 실패하면 프로그램 종료<br>원인을 해결한 뒤 다시 실행 | [`20_exit_on_failure.cpp`](../../cpp/examples/20_exit_on_failure.cpp) |

다음은 애플리케이션이 자동으로 결정하는 경우의 애플리케이션 루프입니다. 매 주기 lifecycle에 따라 남은 상태 전이
함수를 호출한 뒤 명령을 전달하고, 실패하면 `can_reconnect()` 함수로 다시 시도할지 판단합니다.

```cpp
ah2::JointPositionCommand command(hand.get_description());
ah2::Diagnostics diagnostics(hand.get_description());
bool retry_allowed = false;   // 실패 원인을 판단한 뒤에만 clear_fault() 함수를 호출합니다

while (!g_shutdown.load()) {
  try {
    switch (hand.get_lifecycle()) {
      case ah2::HandLifecycle::Faulted:
        if (!retry_allowed) break;
        hand.clear_fault();
        hand.run();
        break;
      case ah2::HandLifecycle::Disconnected: hand.connect(); [[fallthrough]];
      case ah2::HandLifecycle::Connected:    hand.run();     break;
      case ah2::HandLifecycle::Running:      break;
    }
    fill_next_command(command);
    if (hand.set_command(command)) {
      retry_allowed = false;
    } else if (hand.get_lifecycle() == ah2::HandLifecycle::Faulted) {
      hand.get_diagnostics(diagnostics);
      if (!ah2::can_reconnect(diagnostics.error_code)) break;   // 다시 연결해도 해결되지 않으므로 루프를 끝냅니다
      retry_allowed = true;
    }
  } catch (const ah2::Exception& error) {
    if (!ah2::can_reconnect(error)) break;
    retry_allowed = true;
  }
  wait_next_period();
}
```

- `auto_home` 필드를 `true`로 가정하므로 `run()` 함수가 호밍까지 마치고 반환합니다.
- `Faulted` 상태를 처음 확인한 주기에는 `clear_fault()` 함수를 호출하지 않습니다. `set_command()` 함수가 반환한
  `false`의 원인을 `can_reconnect()` 함수로 판단한 뒤, 다음 주기에 `clear_fault()` 함수를 호출합니다.
- 다른 스레드가 `stop()` 함수를 호출하면 `run()` 함수는 예외 없이 반환하고 `set_command()` 함수는 `false`를
  반환합니다. lifecycle이 `Faulted`가 아니므로 루프는 끝나지 않고, 다음 주기에 `run()` 함수를 다시 호출합니다.

다시 시도하지 않는 프로그램은 [`HandManager`](07_cpp_api_reference/hand_manager.md#handmanager-클래스) 객체를 `try`
밖에 선언합니다. 예외로 `try`를 빠져나와도 `HandManager` 객체가 소멸하면서 stop을 확인하고 연결을
끊습니다([6.10 프로그램 종료](#10-프로그램-종료)).

## 10. 프로그램 종료

[`HandManager`](07_cpp_api_reference/hand_manager.md#handmanager-클래스) 객체가 스코프를 벗어나거나 [`destroy()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy)·
[`destroy_all()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy_all) 함수를 호출하면 SDK가 stop을 확인한
뒤 연결을 끊습니다. 파기하지 않고 `exit()`나 잡지 않은 예외로 끝날 때의 동작은
[`~HandManager()`](07_cpp_api_reference/hand_manager.md#handmanagerhandmanager-1)에 있습니다.

[`connect()`](07_cpp_api_reference/hand.md#handconnect) 함수는 애플리케이션이 시그널 핸들러를 설치하지 않은 시그널에 SDK의 시그널 핸들러를 설치합니다.
시그널을 수신했을 때의 동작은 다음과 같습니다.

| 애플리케이션의 시그널 핸들러 | 시그널을 수신했을 때 |
|---|---|
| 설치하지 않은 시그널 | SDK의 시그널 핸들러가 `Running` 상태인 로봇 핸드에 stop 송신<br>이어서 시그널의 기본 동작 실행 |
| 설치한 시그널 | 애플리케이션의 시그널 핸들러만 실행 |

대상 시그널(`SIGINT`·`SIGTERM`·`SIGTSTP` 등)과 시그널별 기본 동작은 `connect()` 함수의 레퍼런스에 있습니다.

애플리케이션의 시그널 핸들러는 종료 요청 플래그만 설정하고, 애플리케이션 루프가 끝난 뒤 `HandManager` 객체가 소멸하게
하십시오. 다음은 시그널 핸들러를 설치하여 종료 요청 플래그만 설정하는 예입니다.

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
> `Running` 상태에서 다음 경우가 발생하면 SDK가 stop을 송신할 수 없어 액추에이터가 마지막 명령을 유지할 수 있으므로, 로봇 핸드를
> 멈추려면 로봇 핸드의 전원을 차단해야 합니다.
>
> - `SIGKILL`·`SIGSTOP` 수신 또는 `_exit()` 함수로 종료
> - 디버거의 프로그램 일시 정지
> - 제어·통신 루프 스레드의 비정상 종료
> - PC 전원 차단, CAN 케이블·어댑터 분리
