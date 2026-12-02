[← AIDIN Hand Gen2 SDK](../../README.ko.md) | [English](../en/06_cpp_usage_guide.md) | 한국어

# C++ 사용 가이드

AIDIN Hand Gen2는 5 손가락을 actuator 16개로 joint 21개(active 16 + passive 5)를 움직이는 로봇
핸드이고, 손끝, 손마디, 손바닥에 촉각 센서가 있습니다. 이 문서는 SDK를 user 애플리케이션에 연결해
제어하는 방법을 설명합니다.
</br>type 구성과 설정에서 시작해 상태 전이, homing, 명령, controller 설정, 한계, 관측, 오류 처리 순으로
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

모든 예제는 결과를 터미널에 출력하고, `Ctrl-C`를 받으면 진행 중인 반복을 중단한 뒤 quick stop을 확인하고
연결을 끊고 종료합니다. 예제마다 첫 주석에 확인 대상과 AIDIN Hand Gen2가 실제로 움직이는지를
적었으므로 실행 전에 읽으십시오.

## 목차

&nbsp;&nbsp;[**1. HandManager와 Hand**](#1-handmanager와-hand)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[1.1 타입](#11-타입)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[1.2 HandConfig](#12-handconfig)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[1.3 생성과 소멸](#13-생성과-소멸)<br>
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
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[7.4.1 제어 주체](#741-제어-주체selected_source)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[7.4.2 명령 입력과 controller 출력](#742-명령-입력과-controller-출력controller_inputcontroller_output)<br>
&nbsp;&nbsp;[**8. Diagnostics**](#8-diagnostics)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.1 Actuator fault](#81-actuator-fault)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[8.2 Diagnostics 기록](#82-diagnostics-기록)<br>
&nbsp;&nbsp;[**9. 오류 처리**](#9-오류-처리)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.1 예외](#91-예외)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.2 실패 감지](#92-실패-감지)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.3 복구 패턴](#93-복구-패턴)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.3.1 직접 관리하는 lifecycle](#931-직접-관리하는-lifecycle)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.3.2 외부에서 관리하는 lifecycle](#932-외부에서-관리하는-lifecycle)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.3.3 실패 시 종료](#933-실패-시-종료)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.4 Faulted에서 복구](#94-faulted에서-복구)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.4.1 수동 복구](#941-수동-복구)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.4.2 자동 복구](#942-자동-복구)

## 1. HandManager와 Hand

### 1.1 타입

SDK는 [`HandManager`](07_cpp_api_reference/hand_manager.md#handmanager)와 [`Hand`](07_cpp_api_reference/hand.md#hand)를 통해 AIDIN Hand Gen2에 접근합니다.

| 타입 | 설명 |
|---|---|
| `HandManager` | `HandConfig`를 검증해 `HandCore`를 생성하고 파기하는 factory. `Hand`를 반환합니다 |
| `Hand` | `HandCore` 하나를 참조하는 handle. 연결·제어·설정·조회를 수행합니다 |

`HandCore`는 CAN FD 통신을 통해 AIDIN Hand Gen2를 제어하는 내부 클래스입니다. public header에 정의가 없어 직접
생성하거나 참조할 수 없고, `HandManager`가 소유하며 `destroy()`로 파기합니다.

### 1.2 HandConfig

[`HandConfig`](07_cpp_api_reference/types_config.md#handconfig)는 `Hand`의 동작을 설정합니다. `interface_name`, `hand_side`, `hand_model`
필드는 생성자 인자이고, 나머지 필드는 기본값이 존재합니다.

다음은 모든 필드를 명시하여 config를 구성하는 예입니다.

```cpp
// 기본값이 아니라 설정 예시입니다. 기본값은 아래 표에 있습니다.
ah2::HandConfig config{"can0", ah2::HandSide::Left, ah2::HandModel::Gen2};  // 생성자 인자 3개는 필수
config.auto_home                 = false;
config.rt_cpu_affinity           = -1;
config.auto_reconnect            = true;
config.auto_reconnect_timeout_ms = 5000;               // ms
config.auto_reconnect_home       = true;
config.disabled_actuators        = {};                 // 예: {3, 7}
```

| 필드 | 타입 | 기본값 | 설명 |
|---|---|---|---|
| `interface_name` | `std::string` | 필수 | CAN interface 이름 |
| `hand_side` | [`HandSide`](07_cpp_api_reference/types_description.md#enum-handside) | 필수 | 로봇 핸드 좌우 구분 (왼손/오른손) |
| `hand_model` | [`HandModel`](07_cpp_api_reference/types_description.md#enum-handmodel) | 필수 | 로봇 핸드 모델 (`Gen2`/`Gen2B`) |
| `auto_home` | `bool` | `true` | [`run()`](07_cpp_api_reference/hand.md#handrun)의 자동 homing 여부.</br> `homing_state` 값이 `Succeeded`가 아닐 때만 수행 |
| `rt_cpu_affinity` | `int` | `-1` | 제어·통신 루프를 실행하는 스레드를 고정할 CPU 번호.</br> `-1`은 고정 안 함.|
| `auto_reconnect` | `bool` | `false` | 통신 오류 발생 시, 자동 재연결 시도 여부 |
| `auto_reconnect_timeout_ms` | `int` | `0` | 자동 재연결 제한 시간 [ms]. </br>`0`은 제한 없음. `auto_reconnect=false`면 무시 |
| `auto_reconnect_home` | `bool` | `false` | 자동 재연결에서 자동 homing 여부. </br> 수동 [`reconnect()`](07_cpp_api_reference/hand.md#handreconnect)에는 적용되지 않음 |
| `disabled_actuators` | `std::vector<int>` | `{}` | 사용하지 않을 [actuator 인덱스](07_cpp_api_reference/types_description.md#actuator-인덱스) |

`interface_name` 필드가 비었거나 `hand_side`·`hand_model` 필드가 정의되지 않은 값이면 생성자가 예외를
던집니다. 제어·통신 루프는 500 Hz로 고정되어 있습니다.

`disabled_actuators` 필드는 전원을 인가하지 않을 actuator를 지정합니다. 물리적으로 없는 actuator 또는
고장으로 당장 사용하지 않을 actuator를 제외하고 구동할 때 사용합니다.
되도록 **finger 단위**로 지정하십시오. `0`~`15` 밖의 인덱스는 `create()`가 무시하고
`disabled_actuators: ignoring out-of-range index <index>` warning log를 남깁니다.

### 1.3 생성과 소멸

[`create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate)는 config를 검증하고 `HandCore`를 생성한 뒤 해당 `HandCore`를 참조하는 `Hand`를
반환합니다. CAN 연결은 [`connect()`](07_cpp_api_reference/hand.md#handconnect)가 수행합니다.

```cpp
ah2::HandManager manager;
ah2::Hand hand = manager.create(config);
```

`Hand`는 복사해도 같은 `HandCore`를 참조합니다. handle이 하나 증가할 뿐 `HandCore`가 증가하지는 않습니다.

```cpp
ah2::Hand copy = hand;       // 같은 hand를 참조합니다
manager.destroy(hand);       // copy도 함께 무효가 됩니다
```

- [`destroy()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy)·[`destroy_all()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy_all)·manager 소멸 뒤에는 파기된 `HandCore`를 참조하던 `Hand`가 모두
  무효가 되고, 메서드를 호출하면 예외를 던집니다.
- `destroy()`는 연결 중이면 actuator quick stop을 확인하고 연결을 끊은 뒤 `HandCore`를 파기하므로,
  `destroy()` 앞의 [`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect)는 생략해도 됩니다.
- `Hand`와 그 사본은 한 스레드에서만 호출하십시오.

`HandManager` 하나가 다수의 `HandCore`를 소유할 수 있습니다. 로봇 핸드 두 대를 함께 사용하려면
`interface_name`과 `hand_side` 필드가 다른 config로 `create()`를 두 번 호출하십시오. hand마다
`HandCore`와 제어·통신 루프가 따로 있어 서로 독립적으로 동작하고, `destroy_all()`이나 manager
소멸은 소유한 `HandCore`를 모두 파기합니다.

> [!TIP]
> 이 장의 내용은 다음 예제로 확인할 수 있습니다.
>
> - [`01_create_and_destroy.cpp`](../../cpp/examples/01_create_and_destroy.cpp): 자원은
>   `HandManager`가 소유하고 `Hand`는 사본을 만들어도 같은 자원을 참조하며, `destroy()` 호출 뒤에는
>   사본까지 예외를 던집니다. 로봇 핸드 없이도 실행됩니다.
> - [`02_two_hands.cpp`](../../cpp/examples/02_two_hands.cpp): `HandManager` 하나로 로봇 핸드 두
>   개를 만들고, 각 로봇 핸드의 cycle이 서로 무관하게 진행되는 것을 출력합니다.

## 2. Lifecycle

### 2.1 Lifecycle 상태

[`Hand`](07_cpp_api_reference/hand.md#hand)의 lifecycle은 [`HandLifecycle`](07_cpp_api_reference/types_state.md#enum-handlifecycle) enum에 정의된 다음 5개 state 중 하나입니다. 현재
lifecycle은 `get_diagnostics()`로 확인합니다.</br></br>

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/lifecycle/lifecycle_dark.svg">
  <img src="../assets/lifecycle/lifecycle.svg" alt="Hand lifecycle 상태 전이">
</picture>

| 상태 | 설명 |
|---|---|
| `Disconnected` | CAN socket이 열리지 않은 상태입니다. `create()` 직후와 `disconnect()` 완료 후의 상태입니다. |
| `Connected` | CAN socket이 열려 있고 state를 수신하지만 제어 명령은 송신하지 않는 상태입니다. |
| `Running` | actuator enable이 확인되어 제어 명령을 송신하는 상태입니다. `set_command()`는 `Running`에서만 동작합니다. |
| `Stopped` | actuator의 quick stop이 확인된 무토크 상태입니다. |
| `Faulted` | 통신 오류나 제어·통신 루프 예외로 인해 통신과 제어가 종료된 상태입니다. `reconnect()`를 통해서만 다른 state로 전이할 수 있습니다. |


### 2.2 상태 전이 호출

상태 전이 함수는 아래 표의 precondition에 해당하는 lifecycle에서 호출할 수 있습니다. 허용되지
않은 state에서 호출하면 `WrongCallOrder` 예외가 발생하고, `Faulted`에서 `reconnect()`가 아닌 함수를
호출하면 `HandFaulted` 예외가 발생합니다. 오류 번호별 정리는
[오류 메시지](13_error_messages.md#3-e2xx-wrongcallorder)에 있습니다.

각 함수는 요청을 전달한 뒤 곧바로 반환하지 않습니다. 표의 confirmation 조건이 확인될 때까지
대기하며, 제한 시간 안에 확인되지 않으면 예외를 던집니다.

| 메서드 | 호출 가능 상태 | 성공 후 상태 | 확인 기준 | 제한 시간 |
|---|---|---|---|---|
| [`connect()`](07_cpp_api_reference/hand.md#handconnect) | `Disconnected` | `Connected` | 첫 state 수신 | 300 ms |
| [`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect) | `Connected` · `Running` · `Stopped` | `Disconnected` | actuator quick stop | 500 ms |
| [`run()`](07_cpp_api_reference/hand.md#handrun) | `Connected` · `Stopped` | `Running` | actuator enable | 4000 ms |
| [`home()`](07_cpp_api_reference/hand.md#handhome) | `Connected` · `Running` · `Stopped` | `Running` | actuator enable과 homing 완료 | 단계별 ([E502](13_error_messages.md#6-e5xx-hardwarefault)) |
| [`stop()`](07_cpp_api_reference/hand.md#handstop) | `Running` | `Stopped` | actuator quick stop | 500 ms |
| [`reconnect()`](07_cpp_api_reference/hand.md#handreconnect) | `Faulted` | `Connected` | 첫 state 수신 | 300 ms |

`auto_home=true`이고 `homing_state` 값이 `Succeeded`가 아니면 `run()`이 homing까지 수행합니다. 이
경우 `run()`에도 `home()`과 같은 제한 시간이 적용됩니다.

이미 postcondition을 만족하는 state에서 같은 함수를 호출하는 경우에는 별도의 동작 없이 성공하고
로그만 남깁니다.

- `Connected` 상태에서 `connect()`
- `Disconnected` 상태에서 `disconnect()`
- `Running` 상태에서 `run()`
- `Stopped` 상태에서 `stop()`

단, postcondition이 이미 **확인된 경우**에만 즉시 성공합니다. state 값은 해당 postcondition이지만
아직 전이 완료가 확인되지 않은 경우에는 확인을 계속 대기합니다.

`home()`의 상세 절차는 [3. Homing](#3-homing)에서 설명합니다. 상태 전이가 적용 중인 명령에
미치는 영향은 [5.3 명령 유지](#53-명령-유지)를 참고하십시오.

> [!NOTE]
> 다음 함수는 lifecycle과 관계없이 `Faulted`를 포함한 모든 state에서 호출할 수 있습니다.
>
> - [`set_max_effort()`](07_cpp_api_reference/hand.md#handset_max_effort)
> - [`set_controller_config()`](07_cpp_api_reference/hand.md#handset_controller_config)
> - [`get_state()`](07_cpp_api_reference/hand.md#handget_state)
> - [`get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics)
> - [`get_command_mode()`](07_cpp_api_reference/hand.md#handget_command_mode)
>
> [`set_command()`](07_cpp_api_reference/hand.md#handset_command)는 예외입니다. lifecycle을 변경하지는 않지만 `Running`에서만 호출할 수
> 있으며, `Idle`을 제외한 명령은 `homing_state` 값이 `Succeeded`여야 합니다. 자세한 조건은
> [5.2 검사와 clamp](#52-검사와-clamp)를 참고하십시오.

### 2.3 전이 확인

상태 전이 함수는 전이 요청을 보낸 뒤 실제 동작이 확인될 때까지 대기합니다. 확인이 완료되어야
함수가 성공적으로 반환합니다. 함수별 확인 대상은 다음과 같습니다.

- `connect()`와 `reconnect()`는 CAN을 통해 첫 state가 수신되는지 확인합니다.
- `run()`은 필요한 actuator가 enable되었는지 확인합니다.
- `stop()`과 `disconnect()`는 필요한 actuator가 quick stop에 도달했는지 확인합니다.
- `home()`은 actuator enable과 homing 완료를 확인합니다.

제한 시간은 [2.2 상태 전이 호출](#22-상태-전이-호출)의 표를 따릅니다.

#### 2.3.1 확인 기준

전이 확인에 포함되는 actuator는 enable과 quick stop에서 서로 다릅니다.

▪ **enable**

- `disabled_actuators` 필드에 지정된 actuator와 fault가 발생한 actuator는 확인 대상에서 제외합니다.
- 제외 후 남은 actuator가 하나 이상이어야 하며, 남은 actuator가 모두 enable되어야 확인에
  성공합니다.
- 따라서 일부 actuator에 fault가 발생하더라도 나머지 actuator가 모두 enable되면 `Running` 상태로
  전이할 수 있습니다.

▪ **quick stop**

- `disabled_actuators` 필드에 지정된 actuator와 한 번도 동작한 적이 없는 actuator는 확인 대상에서
  제외합니다. 한 번도 동작하지 않은 actuator에는 해제할 토크가 없기 때문입니다.
- actuator fault는 quick stop 확인 대상에서 제외하는 조건이 아닙니다.
- fault가 발생하기 전에 동작했던 actuator는 fault 이후에도 quick stop 상태인지 확인합니다.

#### 2.3.2 확인 실패

제한 시간 안에 confirmation 조건이 확인되지 않으면 상태 전이 함수는 예외를 던집니다.

timeout 이후의 lifecycle과 SDK 동작은 호출한 함수에 따라 다릅니다. 같은 함수를 다시 호출하면 직전
호출 상태를 기억해 이어서 처리하는 것이 아니라, **호출 시점의 현재 lifecycle과 actuator state를
기준으로 조건을 다시 확인합니다.**

| 메서드 | 제한 시간 뒤 lifecycle | 동작 |
|---|---|---|
| `connect()` | `Disconnected` | socket을 닫고 `Disconnected`로 되돌아갑니다. |
| `run()` | 변화 없음 | actuator에 quick stop을 지시합니다. 이후 quick stop이 확인되면 `Stopped`가 됩니다. |
| `stop()` | 변화 없음 | quick stop 지시는 유지됩니다. actuator가 마지막으로 수신한 목표를 유지하고 있을 수 있습니다. |
| `disconnect()` | 변화 없음 | CAN 연결을 끊지 않습니다. 강제로 종료해야 하면 [`destroy()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy)를 호출하십시오. |
| `reconnect()` | `Faulted` | socket을 닫은 상태로 `Faulted`에 남습니다. 다시 `reconnect()`를 호출할 수 있습니다. |

confirmation을 대기하는 동안 fault가 발생하면 timeout까지 대기하지 않습니다. 발생한 fault의 원인을
예외로 반환하고 lifecycle은 `Faulted`로 전이합니다. 이후 복구는 `reconnect()`로 수행합니다.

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
[`Idle`](07_cpp_api_reference/types_command.md#idle)을 뺀 모든 [`set_command()`](07_cpp_api_reference/hand.md#handset_command)가 `WrongCallOrder` 예외로 거부됩니다.

[`home()`](07_cpp_api_reference/hand.md#handhome)은 완료까지 대기하고, 실패하면 예외를 던집니다. 다음은 예외를 처리하는 예입니다.

```cpp
try {
  hand.home();
} catch (const ah2::Exception& error) {
  // 다시 시도하거나 actuator fault를 확인합니다
}
```

- `Running`이 아닌 상태에서 호출하면 homing이 actuator를 enable하고, enable이 확인된 시점에
  `Running` 상태가 됩니다. 그래서 [`run()`](07_cpp_api_reference/hand.md#handrun)을 먼저 호출할 필요가 없습니다.
- `auto_home=true`이면 `run()`이 homing을 자동으로 진행합니다. `homing_state` 값이 `Succeeded`가
  아니면 `Running` 상태에서 호출한 `run()`도 homing을 시작하므로, finger가 hard stop까지 이동합니다.
- 성공하면 hard stop에서 1000 count 떨어진 자세를 유지하는 명령이 적용됩니다.
- 실패하면 `HardwareFault` 예외를 던지고 메시지에 실패한 actuator 인덱스가 포함됩니다.
- [`reconnect()`](07_cpp_api_reference/hand.md#handreconnect)는 `homing_state` 값을 `NotRun`으로 되돌리므로 homing을 다시 진행해야 합니다.

> [!WARNING]
> finger가 완전히 펴지지 못하게 막혀 있으면 SDK가 막힌 지점을 hard stop으로 인식해, 원점이
> 어긋난 채 `homing_state` 값이 `Succeeded`가 됩니다. homing 전에 주변을 비우고 완료까지 접촉하지 마십시오.
> 완료는 `homing_state` 값이 `Succeeded`인지 또는 log의 `homing complete`로 확인하십시오.

> [!TIP]
> 이 장의 내용은 다음 예제로 확인할 수 있습니다.
>
> - [`04_homing.cpp`](../../cpp/examples/04_homing.cpp): homing 전에 joint 명령을 전송해
>   `WrongCallOrder` 예외로 거부되는 것을 확인하고, homing 뒤에 같은 명령이 적용되는 것을
>   확인합니다. encoder count를 homing 전후로 함께 출력합니다.

## 4. 제어 설정

control setting은 max effort와 controller 설정 두 가지이며, 명령이 actuator 전송값으로 변환되는
방식을 결정합니다. SDK가 매 cycle 전송하는 값은 actuator마다 position(encoder count)과
effort(정격 전류의 0.1%, 부호가 방향) 둘 중 하나입니다. 정격 전류는 모든 actuator가 400 mA이므로
`1000`(100%)이 400 mA입니다.

두 설정은 lifecycle과 무관하게 언제든 호출할 수 있고
[`reconnect()`](07_cpp_api_reference/hand.md#handreconnect) 이후에도 유지됩니다.

### 4.1 Max effort

max effort는 actuator로 전송되는 effort의 상한입니다. 단위는 정격 전류의 0.1%이고 기본값은
`1000`입니다. `[0, 2000]` 밖의 값을 전달하면 해당 범위로 제한하여 적용합니다.

상한은 [`set_max_effort()`](07_cpp_api_reference/hand.md#handset_max_effort)로 설정합니다. actuator
전체에 같은 값을 적용하려면 `double` 하나를 전달합니다.

```cpp
hand.set_max_effort(1000.0);
```

actuator마다 다르게 적용하려면 `std::array<double, kActuatorCount>`를 전달합니다. 다음 값은
예시입니다.

```cpp
const std::array<double, ah2::kActuatorCount> max_effort = {
    1000.0, 1000.0, 1000.0, 1000.0,   // thumb
     800.0,  800.0,  800.0,           // index
     800.0,  800.0,  800.0,           // middle
     800.0,  800.0,  800.0,           // ring
     800.0,  800.0,  800.0};          // baby
hand.set_max_effort(max_effort);
```

적용 중인 값은 [`get_max_effort()`](07_cpp_api_reference/hand.md#handget_max_effort)로 확인합니다.

### 4.2 Controller

controller는 명령을 actuator에 전송할 값으로 변환합니다. 변환에 사용하는 filter와 gain은
[`ControllerConfig`](07_cpp_api_reference/types_config.md#controllerconfig)에 있고,
[`set_controller_config()`](07_cpp_api_reference/hand.md#handset_controller_config)가 구조체 전체를
인자로 받으므로 두 controller의 설정이 함께 적용됩니다. 호출 시점에는 제약이 없고 다음 cycle부터
반영됩니다. 한 번도 호출하지 않으면 각 필드의 기본값이 적용됩니다.

값이 non-finite이거나 허용 범위 밖이면 `set_controller_config()`가 `InvalidArgument` 예외를 던지고
기존 설정을 유지합니다. 허용 범위는 각 controller 절의 표에 있습니다.

#### 4.2.1 Joint position controller

joint position controller는 joint 각도 명령을 actuator position으로 변환합니다. 입력에는 deadband와
low-pass filter가 적용되어 잡음과 불연속한 변화를 거릅니다.

```cpp
ah2::ControllerConfig controller;
controller.joint_position_controller.filter_enabled = true;
controller.joint_position_controller.cutoff_freq    = 10.0;      // Hz
controller.joint_position_controller.deadband       = 0.000873;  // rad
hand.set_controller_config(controller);
```

| 필드 | 타입 | 기본값 | 설명 |
|---|---|---|---|
| `filter_enabled` | `bool` | `true` | filter 사용 여부. `false`면 deadband와 low-pass filter를 모두 생략 |
| `cutoff_freq` | `double` | `10.0` | 차단 주파수 [Hz]. `0`이면 생략 |
| `deadband` | `double` | `0.000873` | 무시할 변화의 크기 [rad]. `0`이면 생략 |

`cutoff_freq` 값은 입력이 실제로 갱신되는 주기에 맞춥니다. 낮추면 지연이 커지고 높이면 filter 효과가
줄어듭니다.

#### 4.2.2 Joint impedance controller

joint impedance controller는 joint 각도 명령을 actuator effort로 변환합니다. effort가 목표와의
변위에 비례하므로 finger가 외력에 밀리게 두거나 파지력을 제어할 때 사용합니다. `stiffness`는
joint별 0~1이고 damping은 SDK가 정합니다.

다음은 index finger의 j2를 `0.5`로, 나머지 joint를 기본값 `0.8`로 설정하는 예입니다.

```cpp
ah2::ControllerConfig controller;
controller.joint_impedance_controller.stiffness[5] = 0.5;   // index j2
hand.set_controller_config(controller);
```

| 필드 | 타입 | 기본값 | 설명 |
|---|---|---|---|
| `stiffness` | `std::array<double, kActiveJointCount>` | 모두 `0.8` | joint별 stiffness, 0~1 |
| `filter_enabled` | `bool` | `true` | 목표 low-pass filter 사용 여부 |
| `cutoff_freq` | `double` | `10.0` | low-pass filter의 차단 주파수 [Hz], 0 이상 |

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
하나를 전달하여 전송합니다. `Idle`은 빈 struct이고, 나머지 넷은 field가 `target` 하나뿐입니다.
전송한 명령이 유지되는 기간은 [5.3 명령 유지](#53-명령-유지)에 있습니다.

| 명령 구조체 | `target` 필드 | 입력 | Controller | Actuator로 보내는 값 |
|---|---|---|---|---|
| [`Idle`](07_cpp_api_reference/types_command.md#idle) | 없음 | 없음 | 없음 | actuator effort `0` |
| [`JointPositionCommand`](07_cpp_api_reference/types_command.md#jointpositioncommand) | `std::array<double, kActiveJointCount>` | joint position [rad] | joint position | actuator position |
| [`JointImpedanceCommand`](07_cpp_api_reference/types_command.md#jointimpedancecommand) | `std::array<double, kActiveJointCount>` | joint position [rad] | joint impedance | actuator effort |
| [`ActuatorPositionCommand`](07_cpp_api_reference/types_command.md#actuatorpositioncommand) | `std::array<double, kActuatorCount>` | actuator position [encoder count] | 없음 | actuator position |
| [`ActuatorEffortCommand`](07_cpp_api_reference/types_command.md#actuatoreffortcommand) | `std::array<double, kActuatorCount>` | actuator effort [정격 전류의 0.1%] | 없음 | actuator effort |

`target` 필드는 명령 4개 모두 길이가 16이고 finger별 인덱스 묶음이 동일합니다. thumb 4개 뒤에 나머지
finger가 3개씩 배치됩니다. 세 인덱스 공간의 정의는
[API 레퍼런스](07_cpp_api_reference/types_description.md#배열-규칙)에 있습니다.

다음은 명령마다 값을 채워 전송하는 예입니다.

`Idle`은 target field를 갖지 않습니다. actuator를 활성 상태로 유지한 채 effort를 `0`으로 전송하므로
joint를 외력으로 움직이면 저항이 발생하며, 토크를 완전히 제거하려면
[`stop()`](07_cpp_api_reference/hand.md#handstop)을 사용하십시오. 다음은 빈 struct를 전달하는 예입니다.

```cpp
ah2::Idle idle;
hand.set_command(idle);
```

`JointPositionCommand`의 target은 rad 단위입니다.

```cpp
ah2::JointPositionCommand joint_position;
joint_position.target = {
    0.20,  0.35,  0.10, 0.25,   // thumb   j0 j1 j2 j3
    0.08,  0.45,  0.30,         // index   j1 j2 j3
    0.04,  0.55,  0.40,         // middle
   -0.04,  0.65,  0.50,         // ring
   -0.08,  0.75,  0.60};        // baby
hand.set_command(joint_position);
```

`JointImpedanceCommand`의 target도 rad 단위입니다. 동일한 target을 `JointPositionCommand` 대신
`JointImpedanceCommand`로 전달하면 actuator position이 아니라 actuator effort가 전송됩니다.

```cpp
ah2::JointImpedanceCommand joint_impedance;
joint_impedance.target = {
    0.20,  0.35,  0.10, 0.25,   // thumb   j0 j1 j2 j3
    0.08,  0.45,  0.30,         // index   j1 j2 j3
    0.04,  0.55,  0.40,         // middle
   -0.04,  0.65,  0.50,         // ring
   -0.08,  0.75,  0.60};        // baby
hand.set_command(joint_impedance);
```

`ActuatorPositionCommand`의 target은 encoder count 단위이고 controller를 거치지 않습니다. 다음 값은
`JointPositionCommand`에 지정한 target을
[`ik_joint_to_actuator()`](07_cpp_api_reference/hand_kinematics.md#ik_joint_to_actuator)로 변환한
결과이므로 동일한 자세에 해당합니다.

```cpp
ah2::ActuatorPositionCommand actuator_position;
actuator_position.target = {
    26818, 85284, 104265, 26142,  // thumb   a0 a1 a2 a3
    53608, 46004, 17883,          // index   a1 a2 a3
    64654, 60853, 26413,          // middle
    74720, 78521, 35984,          // ring
    87527, 95122, 46613};         // baby
hand.set_command(actuator_position);
```

`ActuatorEffortCommand`의 target은 정격 전류의 0.1% 단위입니다. 부호가 방향을 나타내며 ±`max_effort` 값으로
제한된 뒤 전송됩니다. `300`은 30%에 해당하는 예시입니다.

```cpp
ah2::ActuatorEffortCommand actuator_effort;
actuator_effort.target = {
    300, 300, 300, 300,           // thumb   a0 a1 a2 a3
    300, 300, 300,                // index   a1 a2 a3
    300, 300, 300,                // middle
    300, 300, 300,                // ring
    300, 300, 300};               // baby
hand.set_command(actuator_effort);
```

동일한 인덱스의 joint와 actuator는 서로 대응하지 않습니다. 두 공간의 변환은
[6. Kinematics](#6-kinematics)에 있습니다.

### 5.2 검사와 clamp

`set_command()`는 state를 검사하고, 값을 검사하고,
joint 명령인 경우 target을 동작 범위로 투영한 뒤 명령을 적용합니다. 앞의 두 검사는 명령을
거부하며, 마지막 단계는 값을 수정하여 통과시킵니다.

#### 5.2.1 상태에 따른 거부

state 조건은 `lifecycle` 값이 `Running`이면서 `homing_state` 값이 `Succeeded`라는 두 가지입니다.
만족하지 않으면 명령이 적용되지 않고 `WrongCallOrder` 예외를 던집니다.
`Idle`만 `homing_state` 조건에서 제외되어 `Running` 상태이면 통과합니다.

#### 5.2.2 값에 따른 거부

값 검사를 통과하지 못한 명령은 적용되지 않고 **직전 명령이 그대로 계속 전송됩니다.**
다음 두 조건 중 하나에 해당하는 경우입니다.

- target에 NaN이나 Inf가 있는 경우
- `ActuatorPositionCommand`의 target이 `int32` 범위를 벗어난 경우

값 검사 실패는 예외를 던지지 않습니다. `nan_command_count` 값이 1 늘어나고 warning log가 남습니다.
log는 잘못된 값이 이어지는 동안 한 번만 남고, 정상 값이 전달된 뒤 다시 잘못되면 새로 남습니다.
`nan_command_count` 필드는 [8. Diagnostics](#8-diagnostics)에서 읽습니다.

target을 계산한 직후 애플리케이션이 finite 여부를 검사하기를 권장합니다.

#### 5.2.3 동작 범위 clamp

값 검사를 통과한 joint 명령은 target이 finger별 동작 범위로 투영된 뒤 적용됩니다. 전송 전에
투영 결과를 확인할 필요가 있을 때만 [`clamp()`](07_cpp_api_reference/types_command.md#jointpositioncommandclamp)를 직접 호출합니다.

```cpp
command.clamp();                    // 투영만 미리 확인합니다
```

범위 모델은 [Joint 동작 범위](12_workspace_limits.md)에 있습니다.

> [!IMPORTANT]
> clamp는 동작 범위만 검사합니다. self-collision, 주변 물체, cable, payload는 검사하지 않습니다.
> 충돌·속도·힘 제한은 애플리케이션이 따로 걸어야 합니다.

### 5.3 명령 유지

명령은 다음 `set_command()`까지 유지되지만, `Running` 상태를 벗어나면 무효가 됩니다.
`set_command()`를 받는 state가 `Running`뿐이기 때문입니다. 다시 `Running` 상태가 될 때는 아래 표의
명령에서 시작하므로, 필요한 자세는 `Running` 상태로 복귀한 뒤 다시 전송해야 합니다.

| `Running`으로 돌아가는 경로 | 처음 적용되는 명령 |
|---|---|
| `Stopped`에서 [`run()`](07_cpp_api_reference/hand.md#handrun) | 재개 시점의 자세를 유지하는 명령 |
| homing 성공 | target이 전부 `0`인 `ActuatorPositionCommand` |
| 나머지 경로 | `Idle` |

앞의 두 경로는 자세가 갑자기 무너지지 않도록 SDK가 명령을 채우는 경우입니다. 나머지는 모두
`Idle`이므로 actuator에 토크가 걸리지 않습니다.

> [!TIP]
> 이 장의 내용은 다음 예제로 확인할 수 있습니다. 명령 종류마다 파일이 하나씩입니다.
>
> - [`08_idle.cpp`](../../cpp/examples/08_idle.cpp): `Idle`과 `stop()`을 차례로 실행해 측정 전류와
>   속도의 차이를 출력하고, `Running` 상태를 벗어났다 복귀할 때 어느 명령에서 시작하는지 확인합니다.
> - [`09_joint_position.cpp`](../../cpp/examples/09_joint_position.cpp): 정상 target, 동작 범위를
>   벗어난 target, NaN이 섞인 target을 차례로 전송해 세 검사 중 예외를 던지는 것이 하나뿐임을
>   확인합니다.
> - [`10_joint_impedance.cpp`](../../cpp/examples/10_joint_impedance.cpp): 같은 16개 값을 두 명령
>   struct에 각각 대입해 전송하고, `controller_output_type`·`controller_output` 필드가 달라지는 것을 출력합니다.
> - [`11_actuator_position.cpp`](../../cpp/examples/11_actuator_position.cpp): 측정 count에 offset을
>   더해 target을 만들고, target이 첫 cycle부터 로봇 핸드로 보내는 값에 그대로 반영되는 것과 `int32` 범위 검사를
>   확인합니다.
> - [`12_actuator_effort.cpp`](../../cpp/examples/12_actuator_effort.cpp): 부호를 바꾸며 방향이
>   바뀌는 것을 출력하고, 상한보다 큰 값을 전송해 어느 값이 적용되는지 확인합니다.

## 6. Kinematics

kinematics 함수는 joint 공간과 actuator 공간을 변환하는 free function입니다. [`Hand`](07_cpp_api_reference/hand.md#hand) 없이도 호출할 수
있어, 명령을 전송하기 전에 target을 확인하거나 기록한 encoder 값을 나중에 joint 각도로 변환할
때 사용합니다.

### 6.1 변환 함수

변환 함수는 forward kinematics와 inverse kinematics 두 개이며, 입력과 출력의 단위가 서로
반대입니다. 두 함수 모두 첫 인자로 `HandConfig`에 넣은 것과 같은 hand model을 받습니다.

| 함수 | 입력 | 출력 |
|---|---|---|
| [`fk_actuator_to_joint()`](07_cpp_api_reference/hand_kinematics.md#fk_actuator_to_joint) | `HandModel`, `std::array<int, kActuatorCount>` encoder count | `std::array<double, kJointCount>`, rad |
| [`ik_joint_to_actuator()`](07_cpp_api_reference/hand_kinematics.md#ik_joint_to_actuator) | `HandModel`, `std::array<double, kActiveJointCount>` rad | `std::array<int, kActuatorCount>`, encoder count |

다음은 target을 actuator position으로 변환한 뒤 다시 joint 각도로 되돌리는 예입니다.

```cpp
const auto encoder = ah2::ik_joint_to_actuator(config.hand_model, command.target);
const auto joints  = ah2::fk_actuator_to_joint(config.hand_model, encoder);
```

`get_state().joints.position_rad` 필드는 SDK가 `fk_actuator_to_joint()`로 채운 값입니다. 같은 encoder
값을 직접 전달하면 같은 결과를 얻습니다.

### 6.2 Active joint와 passive joint

active joint는 명령으로 각도를 지정하는 16개이고, passive joint는 지정 대상이 아닌 5개입니다.
inverse kinematics 입력은 active joint 16개이고 forward kinematics 출력은 passive를 포함한
21개이므로, 두 함수는 입력과 출력의 크기가 다릅니다. 배열 배치는 [API 레퍼런스](07_cpp_api_reference/types_description.md#배열-규칙)에
있습니다.

> [!IMPORTANT]
> forward kinematics 결과를 명령의 `target` 필드에 그대로 대입할 수 없습니다. 크기가 21과 16으로 다르므로, passive
> joint를 제거하지 않고 전달하면 의도한 자세와 다른 명령이 전송됩니다.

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

| 필드 | 타입 | 설명 |
|---|---|---|
| `timestamp` | `std::int64_t` | 그 cycle의 시각 |
| `actuators` | [`ActuatorState`](07_cpp_api_reference/types_state.md#actuatorstate) | actuator 16개의 위치·속도·전류 |
| `joints` | [`JointState`](07_cpp_api_reference/types_state.md#jointstate) | joint 21개의 각도·속도·추정 토크 |
| `tactile` | [`TactileState`](07_cpp_api_reference/types_state.md#tactilestate) | 촉각 센서 값 |
| `commanded` | [`CommandedState`](07_cpp_api_reference/types_state.md#commandedstate) | 이번 cycle의 명령 입력과 출력 |

`timestamp` 필드는 `CLOCK_REALTIME` 기준 epoch ns이며, `0`이면 아직 값이 없다는 뜻입니다. rosbag과
시각을 맞추는 용도이고, 주기 측정에는 `last_period_ms` 필드를 사용하십시오. snapshot이 얼마나 지난
값인지 판단하려면 `get_state()`를 호출한 monotonic 시각을 애플리케이션이 함께 기록하십시오.

`get_state()`와 [`get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics)는 각각 최신
버퍼를 개별적으로 읽습니다. 두 호출 사이에 cycle이 하나 경과할 수 있으므로, 양쪽 값을 비교할
때는 한 번 읽은 결과를 재사용하십시오.

### 7.1 ActuatorState

`actuators` 필드는 actuator별 측정값입니다. 배열 순서는 [1.2.3 Actuator](01_specification.md#23-actuator)에 있습니다.

| 필드 | 타입 | 단위 |
|---|---|---|
| `actuators.position_count` | `std::array<std::int32_t, kActuatorCount>` | encoder count |
| `actuators.velocity_rpm` | `std::array<std::int32_t, kActuatorCount>` | rpm |
| `actuators.current_mA` | `std::array<std::int16_t, kActuatorCount>` | mA |

### 7.2 JointState

`joints` 필드는 actuator 값을 kinematics로 joint 공간에 옮긴 값이며, passive joint를 포함해 21개입니다. joint
위치 그림과 배열 순서는 [1.2 Joint와 actuator](01_specification.md#2-joint와-actuator)에, 두 공간의 변환은
[6. Kinematics](#6-kinematics)에 있습니다.

| 필드 | 타입 | 단위 |
|---|---|---|
| `joints.position_rad` | `std::array<double, kJointCount>` | rad |
| `joints.velocity_rad_s` | `std::array<double, kJointCount>` | rad/s |
| `joints.effort_Nm` | `std::array<double, kJointCount>` | N·m |

> [!IMPORTANT]
> `joints.effort_Nm` 필드는 actuator 전류에서 모터 토크 상수를 고려하여 추정한 joint 토크입니다. 구동부의
> 손실과 마찰은 반영하지 않으며, passive joint인 joint4에서는 NaN입니다.

### 7.3 TactileState

`state.tactile` 필드는 finger와 palm의 taxel 값입니다. 센서가 전송한 raw 값을
`std::int32_t`에 그대로 담은 값이라 단위도 정규화도 없습니다. tactile bias를 설정하면 raw 값 대신
bias와의 차이를 담습니다.

| 필드 | 크기 | 설명 |
|---|---|---|
| `tactile.fingers` | `kFingerCount` × `kTactileTaxelsPerFinger` (5 × 17) | finger 인덱스는 [`Finger`](07_cpp_api_reference/types_description.md#enum-finger) enum 순서 |
| `tactile.palm` | `kPalmTactileCount` (58) | palm1 upper 20 + lower 20 + palm2 18 |

taxel 번호 그림과 필드 인덱스의 대응은 [1.3 Tactile 센서](01_specification.md#3-tactile-센서)에 있습니다.

접촉 판정 임계값은 SDK가 기준을 제시하지 않습니다. 접촉이 없는 상태의 값을 tactile bias로 설정하고
bias와의 차이를 확인하십시오.

```cpp
// 아무것도 로봇 핸드에 닿지 않은 상태에서 호출합니다
hand.set_tactile_bias();

// 다음 cycle부터 적용되므로 한 cycle 뒤에 읽습니다
std::this_thread::sleep_for(std::chrono::milliseconds(10));
const HandState state = hand.get_state();            // tactile 필드는 bias와의 차이
const TactileState bias = hand.get_tactile_bias();   // 빼고 있는 값
```

| 호출 | 결과 |
|---|---|
| [`set_tactile_bias()`](07_cpp_api_reference/hand.md#handset_tactile_bias) | 요청만 하고 바로 반환합니다. 다음 cycle의 raw 값이 bias가 됩니다 |
| [`reset_tactile_bias()`](07_cpp_api_reference/hand.md#handreset_tactile_bias) | 요청만 하고 바로 반환합니다. 다음 cycle부터 bias가 `0`입니다 |
| [`get_tactile_bias()`](07_cpp_api_reference/hand.md#handget_tactile_bias) | 지금 빼고 있는 값을 반환합니다. 설정하지 않았으면 모두 `0`입니다 |

bias가 적용된 cycle부터 `state.tactile` 필드는 taxel마다 raw 값에서 bias를 뺀 값이며, 이 값은
음수일 수 있습니다. bias가 적용되면 log에 `tactile bias set` 줄이 남습니다. bias는
`reset_tactile_bias()`를 호출할 때까지 유지되고 `reconnect()`와 `disconnect()` 뒤에도 남습니다.

두 함수는 `Connected`·`Running`·`Stopped`에서 호출할 수 있고 토크가 필요하지 않습니다.
`set_tactile_bias()`는 state를 수신하지 못하는 동안 `CommunicationLost` 예외를 던집니다.

> [!NOTE]
> bias는 한 cycle의 값이라 그 순간의 noise가 함께 들어갑니다. 온도와 오래 쥐고 있던 상태도 값을
> 바꾸므로, 오래 실행하는 애플리케이션은 접촉이 없을 때 `set_tactile_bias()`를 다시 호출하십시오.

### 7.4 CommandedState

`commanded` 필드는 마지막으로 받은 명령과 그 적용 여부를 담습니다.

| 필드 | 타입 | 설명 |
|---|---|---|
| `commanded.selected_source` | [`CommandSource`](07_cpp_api_reference/types_state.md#enum-commandsource) | 제어 주체 |
| `commanded.controller_input_mode` | [`CommandMode`](07_cpp_api_reference/types_command.md#enum-commandmode) | 마지막으로 받은 명령의 종류 |
| `commanded.controller_input` | `std::array<double, 16>` | 마지막으로 받은 명령의 `target` |
| `commanded.controller_output_type` | [`OutputType`](07_cpp_api_reference/types_state.md#enum-outputtype) | `controller_output` 값의 종류 |
| `commanded.controller_output` | `std::array<double, 16>` | 명령을 변환해 로봇 핸드로 보내는 최종 값(actuator 위치나 effort) |

#### 7.4.1 제어 주체(`selected_source`)

| `selected_source` | 명령 적용 | 상황 |
|---|---|---|
| `Command` | 적용됨 | `lifecycle` 값이 `Running`이고 homing을 마침 |
| `Internal` | 적용 안 됨 | `lifecycle` 값이 `Stopped`, homing 진행 중, homing 전 |
| `None` | 적용 안 됨 | `lifecycle` 값이 `Connected`·`Faulted` |

명령이 적용되지 않은 cycle에는 `controller_input_mode` 필드가 명령의 종류를 유지하고, `controller_output_type`
필드는 `None`이며, `controller_input`·`controller_output` 필드는 모두 NaN입니다.

#### 7.4.2 명령 입력과 controller 출력(`controller_input`·`controller_output`)

명령이 적용된 cycle(`selected_source` 값이 `Command`)에는 명령의 종류에 따라 다음 값이 담깁니다.

| 보낸 명령 | `controller_input_mode` | `controller_input` | `controller_output_type` | `controller_output` |
|---|---|---|---|---|
| [`JointPositionCommand`](07_cpp_api_reference/types_command.md#jointpositioncommand) | `JointPosition` | 동작 범위 안으로 투영한 active joint 각도[rad] | `ActuatorPosition` | actuator 위치[encoder count] |
| [`JointImpedanceCommand`](07_cpp_api_reference/types_command.md#jointimpedancecommand) | `JointImpedance` | 동작 범위 안으로 투영한 active joint 각도[rad] | `ActuatorEffort` | actuator effort[정격 전류의 0.1%] |
| [`ActuatorPositionCommand`](07_cpp_api_reference/types_command.md#actuatorpositioncommand) | `ActuatorPosition` | actuator 위치[encoder count] | `ActuatorPosition` | actuator 위치[encoder count] |
| [`ActuatorEffortCommand`](07_cpp_api_reference/types_command.md#actuatoreffortcommand) | `ActuatorEffort` | actuator effort[정격 전류의 0.1%] | `ActuatorEffort` | actuator effort[정격 전류의 0.1%] |
| [`Idle`](07_cpp_api_reference/types_command.md#idle) | `Idle` | 모두 NaN | `ActuatorEffort` | 모두 `0` |

- `controller_input` 필드는 joint 명령이면 active joint 순서이고, 그 밖에는 actuator 순서입니다.
  `controller_output` 필드는 actuator 순서입니다.
- joint 명령은 finger별 [동작 범위](12_workspace_limits.md) 안으로 투영됩니다.
- 정격 전류는 400 mA이고, effort `1000`이 100%입니다.
- 명령이 로봇 핸드로 보내는 값으로 바뀌는 과정은 [5.1 명령 타입](#51-명령-타입)에 있습니다.

다음은 로봇 핸드로 보낸 actuator 위치를 읽어 측정 위치와의 오차를 계산하는 예입니다.

```cpp
if (state.commanded.controller_output_type == ah2::OutputType::ActuatorPosition) {
  const double error = state.commanded.controller_output[0] - state.actuators.position_count[0];
}
```

추종을 확인할 때는 같은 공간끼리 비교하십시오. `controller_output_type`이 `ActuatorPosition`일 때의
`controller_output` 필드와 `state.actuators.position_count` 필드가 짝입니다. rad 단위인 joint 명령의
`controller_input` 값에서 encoder count를 빼면 의미가 없습니다.

effort 계열은 짝이 없습니다. `controller_output_type`이 `ActuatorEffort`일 때 `controller_output` 값은 정격
전류의 0.1% 단위이고 측정값 `actuators.current_mA` 필드는 mA라, 두 값을 직접 비교할 수 없습니다.

> [!TIP]
> 이 장의 내용은 다음 예제로 확인할 수 있습니다.
>
> - [`14_read_state.cpp`](../../cpp/examples/14_read_state.cpp): 필드를 차례로 출력하며 `run()`을
>   호출하기 전에 `controller_output_type` 필드가 `None`인 것과 두 호출이 각각 버퍼를 개별적으로
>   읽는 것을 확인합니다.
> - [`15_tactile.cpp`](../../cpp/examples/15_tactile.cpp): 접촉이 없는 상태에서 `set_tactile_bias()`로
>   bias를 설정하고, 이후 bias와의 차이를 finger와 palm 영역별로 갱신해 출력합니다. 토크를 걸지 않습니다.

## 8. Diagnostics

[`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics)는 SDK와 제어·통신 루프의 상태를 한 구조체에 모은 것이며, [`get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics)가 반환합니다.
호출은 다음 한 줄입니다.

```cpp
const ah2::Diagnostics diag = hand.get_diagnostics();
```

제어·통신 루프가 정상적으로 동작하는 동안 각 필드는 Expected 열의 값을 가집니다. 값이 다르면
If not 열의 절을 보십시오.

| 필드 | 기대 값 | 아니면 |
|---|---|---|
| `lifecycle` | `Running` | [9.4 Faulted에서 복구](#94-faulted에서-복구) |
| `homing_state` | `Succeeded` | [3. Homing](#3-homing) |
| `nan_command_count` | 늘지 않음 | [5.2 검사와 clamp](#52-검사와-clamp) |
| `actuator_health` | fault 없음 | [8.1 Actuator fault](#81-actuator-fault) |

제어·통신 루프의 상태는 다음 네 필드로 확인합니다.

| 필드 | 설명 |
|---|---|
| `control_cycles` | 제어·통신 루프 누적 cycle |
| `deadline_misses` | 계산 시간이 목표 주기를 넘긴 cycle 누적 |
| `last_period_ms` | cycle 시작 사이의 간격 |
| `last_compute_ms` | 마지막 cycle의 계산 시간(RX→FK→IK→TX) |

제어·통신 루프의 동작 여부는 `control_cycles`와 `state.timestamp` 필드를 함께 확인합니다. 양쪽이
함께 증가하면 정상이고, 모두 정지하면 `lifecycle` 값이 `Faulted`이거나 제어·통신 루프가 중단된
상태이며, `timestamp` 값이 `0`이면 아직 유효한 state가 없습니다. 두 값은 `Faulted`가 아닌 동안
프레임 수신 여부와 무관하게 매 cycle 갱신되므로 RX 생존의 근거가 되지 않습니다. RX가 중단되면 약
100 ms 후 `lifecycle` 값이 `Faulted`로 전이하고, 전이 시점부터 양쪽이 정지하며 자동 재연결 중에도
정지 상태를 유지합니다.

주기 준수 여부는 `deadline_misses` 필드로 확인합니다. 500 Hz면 목표 주기가 2 ms이고, 계산 시간이 목표
주기를 넘긴 cycle이 누적됩니다. 순간적으로 급증한 값보다 일정 구간의 증가율을 확인하십시오.
증가율은 두 값의 증분으로 계산합니다.

```text
miss_rate = Δdeadline_misses / Δcontrol_cycles
```

임계값은 CPU·payload·controller와 허용 위험에 따라 달라지므로 SDK가 기준을 제시하지 않습니다.

### 8.1 Actuator fault

actuator fault는 `actuator_health` 필드의 `fault` 배열에 actuator마다 담깁니다. 다음은 fault가 발생한
actuator를 출력하는 예입니다.

```cpp
const auto diag = hand.get_diagnostics();

for (std::size_t i = 0; i < ah2::kActuatorCount; ++i) {
  const auto fault = diag.actuator_health.fault[i];
  if (fault != ah2::ActuatorFault::None) {
    std::cerr << "actuator " << i << ": " << ah2::to_string(fault) << '\n';
  }
}
```

fault가 발생한 actuator는 제어·통신 루프가 fault reset을 반복 시도합니다. fault가 있거나
enable되지 않은 actuator는 명령 적용 대상에서 mask됩니다. 그 actuator로 보내는 위치는 측정 위치로
대체되고 effort는 `0`이 됩니다. 보내는 위치를 `0`으로 떨어뜨리면 로봇 핸드가 급격히 움직이기 때문입니다.

다만 fault가 발생해도 SDK는 스스로 정지하지 않습니다. 대응은 애플리케이션이 결정합니다. 값의 종류는
[`ActuatorFault`](07_cpp_api_reference/types_state.md#enum-actuatorfault) enum에, fault가 보고됐을 때 남는 log와 조치는
[오류 메시지의 E504](13_error_messages.md#6-e5xx-hardwarefault)에 있습니다.

`disabled_actuators` 필드에 지정한 인덱스는 보고 자체가 이루어지지 않으므로, 지정한 목록을 함께 남겨야
"정상이어서 fault가 없는 actuator"와 "보고 대상이 아닌 actuator"를 구분할 수 있습니다.

### 8.2 Diagnostics 기록

진단 기록은 나중에 원인을 추적하기 위한 것이므로, 다음 항목을 같은 시각에 남기십시오.

- `state.timestamp` 필드와 읽은 시점의 monotonic 시각
- [`ActuatorState`](07_cpp_api_reference/types_state.md#actuatorstate)의 position·velocity·current
- [`JointState`](07_cpp_api_reference/types_state.md#jointstate)의 position
- `state.commanded` 필드 전체
- 함께 읽은 `Diagnostics` 전체
- [`get_max_effort()`](07_cpp_api_reference/hand.md#handget_max_effort)와
  [`get_controller_config()`](07_cpp_api_reference/hand.md#handget_controller_config)가 반환하는 설정값

한 번의 호출로 얻은 `Diagnostics`에는 두 시점이 섞여 있으므로, 기록을 맞출 때는 cycle 번호가 아니라
`state.timestamp` 필드와 monotonic 시각을 사용하십시오.

`controller_output` 필드는 `controller_output_type` 필드와 함께 기록하십시오. `controller_output` 값의 단위가
`controller_output_type`에 따라 달라지고, `controller_output_type`이 `None`이면 명령이 적용되지 않은 cycle이라
명령을 변환한 값이 없습니다. 이때 NaN인 `controller_output` 값을 `0`으로 바꿔 기록하면 무토크 명령과 구분되지 않습니다.

> [!TIP]
> 이 장의 내용은 다음 예제로 확인할 수 있습니다.
>
> - [`16_diagnostics.cpp`](../../cpp/examples/16_diagnostics.cpp): 진단 값만 읽어 출력하는
>   monitor입니다. 네 필드와 구간별 증가율, actuator fault를 갱신해 출력하고, 종료할 때 8.2의 기록
>   항목을 한 번에 출력합니다. 토크를 걸지 않으므로 다른 프로그램과 함께 실행할 수 있습니다.

## 9. 오류 처리

이 장은 SDK 호출이 실패했을 때 그것을 알아채고 제어를 다시 시작하는 방법을 다룹니다. 여기서 호출
실패는 `connect()`·`run()`·`home()` 같은 호출이 요청한 동작을 끝내지 못한 경우이며, SDK는 이를 항상
예외로 알립니다.

이름이 비슷한 세 가지를 구별하십시오.

| 종류 | 내용 | 확인 방법 | 절 |
|---|---|---|---|
| 호출 실패 | 호출이 요청한 동작을 끝내지 못함 | 예외 | 9.1~9.3 |
| `Faulted` | 통신과 제어가 멈춘 hand의 상태 | `lifecycle` 값 | [9.4 Faulted에서 복구](#94-faulted에서-복구) |
| actuator fault | actuator가 보고한 오류. lifecycle은 그대로 | `actuator_health` | [8.1 Actuator fault](#81-actuator-fault) |

값이 유효하지 않아 적용되지 않은 명령도 예외가 아니며, `nan_command_count` 값과 warning log로
확인합니다([5.2 검사와 clamp](#52-검사와-clamp)).

### 9.1 예외

[`Exception`](07_cpp_api_reference/types_error.md#exception--stdruntime_error)은 `std::runtime_error`를
상속하고, 실패 분류인 [`ErrorKind`](07_cpp_api_reference/types_error.md#enum-errorkind) enum 값과 오류
번호를 함께 담습니다. `what()`은 오류 번호를 앞에 붙인 메시지입니다.

SDK는 던진 예외를 log에 남기지 않습니다. 실패를 기록하려면 catch에서 `what()`을 한 번 남기십시오.
같은 실패가 주기마다 반복되는 loop라면, 반복을 얼마나 줄여 남길지도 애플리케이션이 정합니다.

다음은 예외에서 분류·번호·사유를 읽는 예입니다.

```cpp
try {
  hand.run();
} catch (const ah2::Exception& error) {
  const ah2::ErrorKind kind = error.kind();   // 무엇을 점검해야 하는지
  const std::uint16_t code  = error.code();   // 오류 번호. E202이면 202
  const char* reason        = error.what();   // "[right] [E202] cannot run hand: not connected"

  // 세 값의 처리는 application이 결정합니다. 구조는 9.3 Recovery patterns에 있습니다
}
```

`what()`에 오류 번호가 들어 있으므로 사유를 상위에 전달할 때는 `what()`만 넘겨도 됩니다. 전달받은
값으로 제어를 재개하는 방법은 [9.3 복구 패턴](#93-복구-패턴)에 있고, 상위에 사유를
반환하는 예는 9.3.2에 있습니다.

번호별 원인과 조치는 [오류 메시지](13_error_messages.md)에서 찾고, 번호의 범위와 분류는
[1.2 번호 범위](13_error_messages.md#12-번호-범위)에 있습니다. 분류와 번호는 log에 기록해 원인을
찾을 때 씁니다. 복구 절차는 분류나 번호가 아니라 lifecycle로 정하십시오. 같은 번호가 서로 다른
lifecycle에서 발생하기 때문입니다. 다만 `HandFaulted`는 호출한 순간 `Faulted`였다는 뜻이므로,
이 분류를 받았다면 [9.4 Faulted에서 복구](#94-faulted에서-복구)의 절차를 따르면 됩니다.

### 9.2 실패 감지

실패를 감지하는 경로는 두 가지이고, 경로마다 감지하는 실패가 다릅니다.

| 경로 | 감지 대상 |
|---|---|
| 예외 | 애플리케이션이 호출한 함수가 실패한 경우 |
| [`get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics)의 `lifecycle` | 제어·통신 루프가 스스로 정지한 경우 |

`Faulted` 상태로의 전이는 제어·통신 루프만 수행합니다. 로봇 핸드가 자세를 유지하는 동안 통신이
끊기면 다음 호출 전까지 예외가 발생하지 않으므로, `lifecycle` 필드를 주기적으로 읽어야 제때
감지합니다. [`get_state()`](07_cpp_api_reference/hand.md#handget_state)와 `get_diagnostics()`는 `Faulted` 상태에서도 예외를 던지지 않으므로
감시에 사용할 수 있습니다.

반대로 예외가 발생했다고 `Faulted` 상태가 된 것도 아닙니다. [`connect()`](07_cpp_api_reference/hand.md#handconnect)가 실패하면
`Disconnected` 상태로 되돌아가고, [`run()`](07_cpp_api_reference/hand.md#handrun)·[`stop()`](07_cpp_api_reference/hand.md#handstop)·[`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect)가 확인에 실패하면
lifecycle은 유지됩니다. 자세한 내용은 [2.3 전이 확인](#23-전이-확인)에 있습니다.

예외 없이 lifecycle이 바뀌는 경우도 있습니다. `auto_reconnect` 값이 `true`이면 복구하는 동안
`Faulted` 상태에서 `Connected` 상태를 지나 `Running` 상태까지 자동으로 복귀하고, 다른 경로가 `stop()`을 호출하면
`Stopped` 상태가 됩니다. 어느 쪽도 호출이 실패한 것이 아니므로 예외는 발생하지 않습니다. 그래서
`lifecycle` 필드를 매 주기 확인하는 9.3.1 구조가 예외 없는 lifecycle 변화까지 반영합니다.

### 9.3 복구 패턴

복구를 어느 단계부터 수행할지는 현재 lifecycle이 결정합니다. 직전에 호출한 함수를 기억할 필요가
없습니다.

| Lifecycle | 재개 지점 |
|---|---|
| `Faulted` | `reconnect()` ([9.4 Faulted에서 복구](#94-faulted에서-복구)) |
| `Disconnected` | `connect()` |
| `Connected` · `Stopped` | `run()` |
| `Running` | 곧바로 명령 전송 |

전이 호출은 모두 블로킹입니다. 대기하는 동안 제어·통신 루프는 계속 동작하고 actuator는 마지막
명령을 유지하므로 위험하지는 않지만, 호출한 스레드가 확인에 소요되는 시간만큼 정지합니다.
호출별 시간은
[2.2 상태 전이 호출](#22-상태-전이-호출)에 있습니다.

애플리케이션은 lifecycle을 누가 정하느냐에 따라 아래 세 가지 구조로 나눌 수 있습니다. 어느 구조든
예외는 한 곳에서 받으면 됩니다.

| 패턴 | Lifecycle 관리 주체 | catch |
|---|---|---|
| [Self-managed](#931-직접-관리하는-lifecycle) | 루프가 결정합니다. 항상 `Running`을 유지합니다 | 루프 안에 하나 |
| [Externally managed](#932-외부에서-관리하는-lifecycle) | 외부가 결정합니다. `run`·`stop`·`disconnect`를 지시받습니다 | 요청 처리 함수에 하나 |
| [실패 시 종료](#933-실패-시-종료) | 결정하지 않습니다. 순서대로 호출하고 실패하면 종료합니다 | 전체를 감싸는 하나 |

`auto_reconnect`와 `auto_home` 값과 관계없이 세 구조를 그대로 쓸 수 있습니다. 예제마다 두 값을
다르게 둔 것은 여러 경우를 보여 주기 위해서이고, 두 값이 복구에 주는 영향은 9.4에서 다룹니다.

세 예제에서 `ah2::` 접두어가 없는 이름은 애플리케이션이 채울 자리이고, 필요한 항목은 각 예제
상단의 선언에 명시했습니다.

#### 9.3.1 직접 관리하는 lifecycle

self-managed 구조는 매 주기 lifecycle을 확인해 미완료 단계를 수행한 뒤 명령을 전송합니다. 첫
주기에는 `Disconnected` 상태가므로 같은 switch가 초기 연결까지 처리합니다.

루프가 담당하는 것은 lifecycle을 `Running`으로 유지하는 일이고, 명령의 출처는 무관합니다.
`next_command()`는 코드에 고정한 궤적일 수도, 파일에서 읽은 기록일 수도, 상위 제어기가 전송한
목표일 수도 있습니다. 다만 상위에서 수신하는 경우라면 복구하는 동안 상위와의 통신이 중단된다는 점을
감안하십시오. 상위가 중단을 허용하지 못하면 9.3.2 구조가 적합합니다.

다음은 lifecycle 확인과 명령 전송을 한 루프에 둔 예입니다.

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

ah2::JointPositionCommand next_command()
{
  // 이번 주기에 보낼 목표를 만들어 반환합니다. 여기서는 고정 자세를 예로 들었습니다
  ah2::JointPositionCommand command;
  command.target = {
      0.20,  0.35,  0.10, 0.25,   // thumb   j0 j1 j2 j3
      0.08,  0.45,  0.30,         // index   j1 j2 j3
      0.04,  0.55,  0.40,         // middle
     -0.04,  0.65,  0.50,         // ring
     -0.08,  0.75,  0.60};        // baby
  return command;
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
    config.auto_home           = true;   // run()이 homing까지 처리합니다
    config.auto_reconnect      = true;   // 통신 오류는 제어·통신 루프가 복구합니다
    config.auto_reconnect_home = true;

    // manager가 scope를 벗어나면 소유한 hand를 파기합니다. 파기는 quick stop을 확인하고
    // 연결을 끊으므로 stop()·disconnect()를 따로 부르지 않아도 됩니다
    ah2::HandManager manager;
    ah2::Hand hand = manager.create(config);
    hand.set_max_effort(1000.0);         // lifecycle과 무관하므로 여기서 설정합니다

    // 마지막으로 출력한 사유. 주기마다 반복되는 실패는 한 번만 출력합니다
    std::string last_error;

    while (!shutdown_requested()) {
      try {
        switch (hand.get_diagnostics().lifecycle) {
          case ah2::HandLifecycle::Faulted:      hand.reconnect();  [[fallthrough]];
          case ah2::HandLifecycle::Disconnected: hand.connect();    [[fallthrough]];
          case ah2::HandLifecycle::Connected:
          case ah2::HandLifecycle::Stopped:      hand.run();        break;
          case ah2::HandLifecycle::Running:      break;
        }
        hand.set_command(next_command());
        last_error.clear();
      } catch (const ah2::Exception& error) {
        // 이 주기를 건너뛰면 다음 주기의 switch가 남은 단계를 수행합니다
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

try가 둘이지만 역할이 다릅니다. 바깥은 시작하지 못한 경우라 종료하고, 안쪽은 운전 중 실패라
다음 주기로 이어갑니다. 안쪽 실패는 복구될 때까지 주기마다 같은 사유로 반복되므로, 사유가 바뀔
때만 출력합니다.

switch를 catch가 아니라 try 안에 배치한 이유는 셋입니다. `reconnect()` 같은 복구 호출도
실패할 수 있으므로 복구 실패까지 같은 catch가 잡아야 하고, 첫 주기가 `Disconnected` 상태라 초기
연결까지 같은 코드가 처리하며, 예외 없이 lifecycle이 바뀌는
상황([9.2](#92-실패-감지))도 반영하기 때문입니다. `get_diagnostics()`는 lock-free
버퍼를 읽을 뿐이고 `Running` 상태이면 switch가 곧바로 끝나므로 매 주기 확인해도 부담이 없습니다.

#### 9.3.2 외부에서 관리하는 lifecycle

externally managed 구조는 외부가 `run`·`stop`·`disconnect`까지 지시합니다. 루프가 스스로 `run()`을
호출하면 사용자가 내린 `stop()` 지시를 무효화하게 되므로, 9.3.1의 switch를 사용하지 마십시오.

다음은 외부 요청을 받아 lifecycle을 전이하는 예이며, 복구까지 사용자가 지시하도록
`auto_reconnect` 값을 껐습니다. 통신 오류만 SDK가 처리하도록 하려면 켜 두어도 되고, 켜 두면 사용자가
`Reconnect`를 지시할 일이 줄어듭니다.

```cpp
#include <cstdio>
#include <optional>
#include <string>
#include <aidin_hand2/aidin_hand2.hpp>

namespace ah2 = aidin_hand2;

// ------------------------------ Application ---------------------------------
// 명령을 받고 결과를 보내는 방법은 통신 방식에 따라 다릅니다

enum class Kind { Connect, Disconnect, Run, Stop, Home, Reconnect, Command };

struct Request {
  Kind kind;
  ah2::JointPositionCommand command;   // kind가 Command일 때만 씁니다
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

void send_state(ah2::HandLifecycle lifecycle, ah2::HomingState homing)
{
  // 현재 상태를 client에 내보냅니다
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
    config.auto_home      = false;   // homing 시점을 사용자가 지시하게 둡니다
    config.auto_reconnect = false;   // 복구도 사용자가 지시하게 둡니다

    // manager가 scope를 벗어나면 소유한 hand를 파기하며 quick stop까지 확인합니다
    ah2::HandManager manager;
    ah2::Hand hand = manager.create(config);

    while (!shutdown_requested()) {
      // 명령이 없는 동안에도 Faulted가 될 수 있으므로 상태는 계속 내보냅니다.
      // get_diagnostics()는 Faulted에서도 예외를 던지지 않습니다
      const ah2::Diagnostics diag = hand.get_diagnostics();
      send_state(diag.lifecycle, diag.homing_state);

      if (auto request = poll_request(); request) {
        try {
          switch (request->kind) {
            case Kind::Connect:    hand.connect();                    break;
            case Kind::Disconnect: hand.disconnect();                 break;
            case Kind::Run:        hand.run();                        break;
            case Kind::Stop:       hand.stop();                       break;
            case Kind::Home:       hand.home();                       break;
            case Kind::Reconnect:  hand.reconnect();                  break;
            case Kind::Command:    hand.set_command(request->command); break;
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

exit on failure 구조는 한 번 실행하고 종료하는 프로그램에서 전체를 하나의 try로 감쌉니다. 복구할
이유가 없으므로 실패하면 그대로 종료합니다. homing만 수행하는 캘리브레이션, 상태를 한 번 읽는
진단 도구, 정해진 자세를 재생하는 테스트가 해당합니다. 실패하면 원인을 해결한 뒤 다시
실행합니다.

다음은 logging 설정부터 종료까지 순서대로 호출하는 예입니다. AIDIN Hand Gen2가 실제로 움직이므로
target과 effort 상한은 환경에 맞게 변경하십시오. log 설정은 [C++ 로깅](08_cpp_logging.md)에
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
  ah2::set_log_to_console(true);
  ah2::set_log_to_file("/var/log/my_robot/aidin-hand2.log");   // create()보다 먼저 정합니다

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

    ah2::JointPositionCommand command;
    command.target = {
        0.20,  0.35,  0.10, 0.25,   // thumb   j0 j1 j2 j3
        0.08,  0.45,  0.30,         // index   j1 j2 j3
        0.04,  0.55,  0.40,         // middle
       -0.04,  0.65,  0.50,         // ring
       -0.08,  0.75,  0.60};        // baby
    hand.set_command(command);
    std::this_thread::sleep_for(std::chrono::seconds(1));
  } catch (const ah2::Exception& error) {
    std::fprintf(stderr, "%s\n", error.what());   // SDK는 던진 예외를 log에 남기지 않습니다
    exit_code = 1;
  }

  ah2::flush_log();
  return exit_code;
}
```

### 9.4 Faulted에서 복구

`Faulted` 상태에서 벗어나는 public 수단은 [`reconnect()`](07_cpp_api_reference/hand.md#handreconnect) 하나입니다. 물리적 원인을 제거한 뒤에도 계속
실패하면 해당 hand를 파기하고 새로 생성하는 방법이 있습니다. [`destroy()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy)는 어느 상태에서든
호출할 수 있으므로 [`create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate)로 재시작합니다.

복구를 누가 수행하는지는 `auto_reconnect` 값이 결정합니다.

| `auto_reconnect` | 복구 주체 | 애플리케이션 |
|---|---|---|
| `false` (기본) | 애플리케이션 | `Faulted`를 확인하고 `reconnect()`를 호출합니다 |
| `true` | 제어·통신 루프 | 통신 오류라면 대기합니다. 제어·통신 루프 예외라면 직접 호출해야 합니다 |

#### 9.4.1 수동 복구

수동 복구는 `Faulted` 상태를 확인한 애플리케이션이 `reconnect()`부터 순서대로 호출하는 절차입니다.

```cpp
hand.reconnect();   // 성공하면 Connected
hand.run();         // auto_home=true이면 homing까지 여기서 끝납니다
```

`reconnect()`가 되돌리는 것은 `homing_state` 필드와 직전 명령입니다([5.3 명령 유지](#53-명령-유지)).
`max_effort` 값과 [`ControllerConfig`](07_cpp_api_reference/types_config.md#controllerconfig) 설정은 그대로 유지됩니다. 이후 절차는
`auto_home` 값에 따라 갈립니다.

- `auto_home=true`(기본) → 이어지는 `run()`이 homing부터 수행합니다.
  [`home()`](07_cpp_api_reference/hand.md#handhome)을 따로 호출할 필요가 없습니다.
- `auto_home=false` → `run()`이 곧바로 `Running` 상태가 되지만 명령이 [`Idle`](07_cpp_api_reference/types_command.md#idle)이라
  actuator가 무토크 상태로 남습니다. `home()`이 성공하기 전에는 `Idle`이 아닌 명령이 거부되므로
  `home()`을 호출하십시오.

#### 9.4.2 자동 복구

`auto_reconnect=true`이면 제어·통신 루프가 스스로 복구합니다. 다만 정지한 원인에 따라 갈립니다.

- 통신 오류 → 연결이 복구될 때까지 재시도합니다
- 제어·통신 루프 예외 → 동작하지 않습니다. `reconnect()`를 직접 호출하십시오

둘 중 어느 쪽인지는 [`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics)의
`fault_code` 필드로 갈립니다. `404`·`405`면 통신 오류이고 `702`면 제어·통신 루프 예외입니다.
`Faulted`에서 거부된 호출은 원인과 상관없이 `HandFaulted`(E601)를 던지고, 같은 원인 번호를 메시지
괄호 안에 적습니다([E6xx `HandFaulted`](13_error_messages.md#7-e6xx-handfaulted)).

자동 복구는 [9.4.1](#941-수동-복구)의 수동 절차와 **동작이 다릅니다.** 제어를 스스로 다시
요구하므로, `run()`을 따로 호출하지 않아도 actuator enable이 확인되는 시점에 `Running` 상태로
복귀합니다.
`auto_reconnect_home=true`이면 재개 전에 homing도 수행합니다.

`homing_state` 값은 `auto_reconnect_home` 값과 무관하게 `NotRun`으로 돌아갑니다. 그래서
`auto_reconnect_home=false`로 두면 복구 뒤 `Idle`이 아닌
[`set_command()`](07_cpp_api_reference/hand.md#handset_command)가 `WrongCallOrder`
예외로 거부되므로, 애플리케이션이 `home()`을 직접 호출해야 합니다.

`auto_reconnect_timeout_ms` 값이 `0`이면 제한이 없으므로, 오래 복구 중인 상태를 정상 운전으로
오해하지 않도록 `lifecycle`과 `control_cycles` 필드를 따로 감시하십시오. 시한을 넘기면 자동 복구를 포기하고
`Faulted` 상태로 남으므로 `reconnect()`를 직접 호출해야 합니다.

> [!TIP]
> 이 장의 내용은 다음 예제로 확인할 수 있습니다. 뒤의 세 항목이 9.3의 세 구조에 각각 대응합니다.
>
> - [`17_fault_recovery.cpp`](../../cpp/examples/17_fault_recovery.cpp): 예외를 처리하며 `kind()`로
>   점검 대상을 구분하고, `Faulted` 상태에서 복구해 명령을 다시 전송합니다. 복구 시도 횟수에 상한을
>   둡니다.
> - [`18_self_managed.cpp`](../../cpp/examples/18_self_managed.cpp): 9.3.1의 구조입니다. 매 cycle
>   lifecycle을 읽어 빠진 단계를 채우므로 첫 cycle이 초기 연결을 수행합니다.
> - [`19_external_server.cpp`](../../cpp/examples/19_external_server.cpp) ·
>   [`19_external_client.cpp`](../../cpp/examples/19_external_client.cpp): 9.3.2의 구조입니다. server가
>   로봇 핸드를 소유하고 client는 요청만 보냅니다. server를 먼저 실행하십시오.
> - [`20_exit_on_failure.cpp`](../../cpp/examples/20_exit_on_failure.cpp): 9.3.3의 구조입니다. 첫
>   실패에서 종료하며, 소멸자가 실패 경로에서도 동작하도록
>   [`HandManager`](07_cpp_api_reference/hand_manager.md#handmanager)를 `try` 밖에 선언합니다.
