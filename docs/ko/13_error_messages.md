[← AIDIN Hand Gen2 SDK](../../README.ko.md) | [English](../en/13_error_messages.md) | 한국어

# 오류 메시지와 조치

SDK가 예외와 log에 붙이는 오류 번호(`E401` 등)로 원인과 조치를 찾는 문서입니다. 호출 순서와 배경은
[C++ 사용 가이드](06_cpp_usage_guide.md), 심볼과 필드는 [API 레퍼런스](07_cpp_api_reference.md)에 있습니다.
log를 남기고 전달하는 방법은 [C++ 로깅](08_cpp_logging.md)을 보십시오.

## 목차

&nbsp;&nbsp;[**1. 메시지 읽는 법**](#1-메시지-읽는-법)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[1.1 메시지 형식](#11-메시지-형식)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[1.2 번호 범위](#12-번호-범위)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[1.3 Faulted에서 거부된 호출](#13-faulted에서-거부된-호출)<br>
&nbsp;&nbsp;[**2. E1xx 인자와 설정**](#2-e1xx-인자와-설정)<br>
&nbsp;&nbsp;[**3. E2xx 호출 순서**](#3-e2xx-호출-순서)<br>
&nbsp;&nbsp;[**4. E3xx CAN 설정**](#4-e3xx-can-설정)<br>
&nbsp;&nbsp;[**5. E4xx 통신**](#5-e4xx-통신)<br>
&nbsp;&nbsp;[**6. E5xx Actuator**](#6-e5xx-actuator)<br>
&nbsp;&nbsp;[**7. E6xx 제어·통신 루프**](#7-e6xx-제어통신-루프)<br>
&nbsp;&nbsp;[**8. E9xx 예상하지 못한 오류**](#8-e9xx-예상하지-못한-오류)<br>
&nbsp;&nbsp;[**9. Actuator 오류 코드와 issue**](#9-actuator-오류-코드와-issue)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.1 Actuator 오류 코드](#91-actuator-오류-코드)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.2 Actuator issue](#92-actuator-issue)

## 1. 메시지 읽는 법

### 1.1 메시지 형식

[`Exception`](07_cpp_api_reference/types_error.md#exception--stdruntime_error)의 `what()`과 log의
오류 줄은 같은 모양입니다.

```text
[<side>] [E<code>] cannot <action>: <reason> (<detail>)    예외의 what()
[<side>] [E<code>] <event> (<detail>)                      log에만 남는 사건
```

- 아래 번호별 메시지는 `[<side>]`를 빼고 번호부터 적습니다.
- 번호마다 원인·상태·조치를 적고, 함수마다 다르면 "`stop()`이 실패한 경우"처럼 나눠 적습니다.
- `destroy()`는 정지를 확인하지 못해도 예외를 던지지 않고 같은 메시지를 log에 남깁니다.

log 파일에서 같은 번호를 찾으면 원인을 판단할 값이 함께 있습니다.

- 로봇 핸드가 `Faulted` 상태가 된 사건의 critical 줄은 끝에 Diagnostics 표가 붙습니다. 표에는 `alert`,
  `lifecycle`, 이번 운전에서 센 actuator 오류, actuator마다의 enable·issue·오류 코드, CAN 프레임별 수신
  간격이 있습니다.
- CAN 설정·통신·actuator처럼 애플리케이션 코드 밖에 원인이 있는 실패(E3xx 이상)는 예외와 같은 문구가 debug
  level로 log 파일에 남고, 그 아래에 실패한 순간의 Diagnostics 표가 붙습니다. 인자나 호출 순서가 틀린
  실패(E1xx·E2xx)는 남지 않습니다.
  - 로봇 핸드의 프레임을 하나도 받지 못한 실패는 문구만 남습니다.
  - 실패한 호출이 로봇 핸드를 `Faulted` 상태로 만들었으면 위의 critical 줄이 이 기록을 대신합니다.

log 파일의 위치와 표의 읽는 법은 [8.5 Log 기록](08_cpp_logging.md#5-log-기록)에 있습니다.

### 1.2 번호 범위

백의 자리가 원인을 확인할 곳을 나타냅니다.

| 코드 | 확인할 곳 |
|---|---|
| E1xx | 함수에 넘긴 인자나 `HandConfig` 설정 값이 잘못됨 |
| E2xx | 호출 순서. 현재 lifecycle에서 허용되지 않는 호출 |
| E3xx | PC의 CAN 설정. CAN interface를 열지 못함 |
| E4xx | 통신. 로봇 핸드의 프레임이 오지 않거나 송신이 실패함 |
| E5xx | Actuator. 응답이 없거나, 오류를 보고하거나, 요청한 상태에 도달하지 못함 |
| E6xx | SDK의 제어·통신 루프 |
| E9xx | 예상하지 못한 오류. SDK 내부 오류 |

E3xx·E401·E403·E404는 원인을 해결한 뒤 다시 연결하면 나아질 수 있는 실패이고,
[`can_reconnect()`](07_cpp_api_reference/types_error.md#can_reconnect)가 `true`를 반환합니다.

번호별 조치로 해결되지 않거나 같은 오류가 반복되면 SDK log와 애플리케이션이 남긴 `what()`을 함께
전달해 문의해 주십시오. SDK 내부 오류라고 적힌 번호는 바로 문의해 주십시오. 보고 채널은
[빌드와 설치](05_sdk_build_and_install.md)에 있는 issue 트래커입니다.

### 1.3 Faulted에서 거부된 호출

`lifecycle` 필드가 `Faulted`이면 [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault)와
[`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect)만 허용됩니다. 다른 호출은 로봇 핸드를
`Faulted` 상태로 만든 사건의 번호로 거부됩니다.

```text
[E<code>] cannot <action>: hand faulted (<event>)
```

- 원인: `Faulted` 상태에서 `clear_fault()`·`disconnect()`가 아닌 함수를 호출함. 번호와 괄호 안은 `Faulted` 상태로 만든 사건입니다. 같은 번호가 [`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics)의 `error_code` 필드에 있습니다
- 상태: `Faulted`로 남습니다
- 조치: 그 번호의 조치를 따른 뒤 `clear_fault()`를 호출합니다

| `<event>` | 번호 |
|---|---|
| `quick stop not confirmed` | [E402](#5-e4xx-통신) |
| `communication lost` | [E403](#5-e4xx-통신) |
| `CAN TX failed` | [E404](#5-e4xx-통신) |
| `quick stop timed out` | [E505](#6-e5xx-actuator) |
| `actuator errors not cleared: <list>` | [E506](#6-e5xx-actuator) |
| `actuator error limit reached: <list>` | [E507](#6-e5xx-actuator) |
| `control loop terminated` | [E602](#7-e6xx-제어통신-루프) |
| `fault clear failed` | 실패한 `clear_fault()`의 번호(E3xx·E401·E501 등) |

`<list>`는 `2 OverCurrentError`처럼 actuator 인덱스와 오류 이름을 쉼표로 이은 값입니다. 원인이 기록되지
않은 `Faulted` 상태에서는 E902와 괄호 없는 `hand faulted`로 거부되며, 이는 SDK 내부 오류입니다.

## 2. E1xx 인자와 설정

이 범위의 예외를 던진 호출은 아무것도 바꾸지 않습니다. 값을 고쳐 다시 호출하십시오.

- `cannot create HandConfig`로 시작하는 E101~E103은 [`HandConfig`](07_cpp_api_reference/types_config.md#handconfig) 생성자가 던지며 log에는 남지 않습니다.
- 길이는 맞고 값이 잘못된 명령은 예외 없이 버려지고 직전 명령이 계속 전송됩니다([5.2.2 값에 따른
  거부](06_cpp_usage_guide.md#522-값에-따른-거부)).

---

```text
[E101] cannot create HandConfig: interface_name must not be empty
```

- 원인: 생성자의 첫 인자가 빈 문자열

```text
[E102] cannot create HandConfig: hand_side must be HandSide::Left or HandSide::Right
```

- 원인: `hand_side` 값이 enum 범위 밖

```text
[E103] cannot create HandConfig: hand_model must be HandModel::Gen2 or HandModel::Gen2B
[E103] cannot create hand: hand_model must be HandModel::Gen2 or HandModel::Gen2B
[E103] cannot get description: hand_model must be HandModel::Gen2 or HandModel::Gen2B
[E103] cannot compute kinematics: hand_model must be HandModel::Gen2 or HandModel::Gen2B
```

- 원인: `hand_model` 값이 enum 범위 밖. 던지는 곳은 줄 순서대로 `HandConfig` 생성자, 생성자 뒤에 `hand_model` 필드를 바꾼 `HandConfig`를 받은 [`create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate), [`get_description()`](07_cpp_api_reference/types_description.md#get_description), [kinematics 함수](07_cpp_api_reference/hand_kinematics.md)입니다
- 조치: 문자열에서 바꿀 때는 [`parse_hand_model()`](07_cpp_api_reference/types_description.md#parse_hand_model)을 씁니다

```text
[E104] cannot <action>: connection mode is tactile only
```

- 원인: `connection_mode` 필드가 `ConnectionMode::TactileOnly`인 hand에서 [`run()`](07_cpp_api_reference/hand.md#handrun)이나 [`home()`](07_cpp_api_reference/hand.md#handhome)을 호출함. `TactileOnly`는 tactile 프레임만 읽고 actuator를 제어하지 않습니다
- 조치: actuator를 제어하려면 [`ConnectionMode`](07_cpp_api_reference/types_config.md#enum-connectionmode)를 `HandAndTactile`이나 `HandOnly`로 바꾼 `HandConfig`로 hand를 다시 만듭니다

```text
[E105] cannot set max effort: limit contains NaN/Inf
```

- 원인: [`set_max_effort()`](07_cpp_api_reference/hand.md#handset_max_effort) 인자에 NaN이나 Inf가 있음. 범위 밖의 값은 거부하지 않고 `[0, 2000]`으로 자릅니다

```text
[E106] cannot set controller config: joint position cutoff_freq and deadband must be finite and >= 0
```

- 원인: [`JointPositionConfig`](07_cpp_api_reference/types_config.md#jointpositionconfig)의 두 값 중 하나가 non-finite이거나 음수

```text
[E107] cannot set controller config: joint impedance stiffness must be finite and in [0, 1]
```

- 원인: [`JointImpedanceConfig`](07_cpp_api_reference/types_config.md#jointimpedanceconfig)의 `stiffness` 배열에 non-finite이거나 `[0, 1]` 밖의 값이 있음

```text
[E108] cannot set controller config: joint impedance cutoff_freq must be finite and >= 0
```

- 원인: `JointImpedanceConfig`의 `cutoff_freq` 값이 non-finite이거나 음수

```text
[E109] cannot set command: target has <n> values, expected <count>
[E109] cannot clamp command: target has <n> values, expected <count>
[E109] cannot set max effort: limit has <n> values, expected <count>
[E109] cannot set controller config: stiffness has <n> values, expected <count>
[E109] cannot compute kinematics: <input> has <n> values, expected <count>
```

- 원인: 넘긴 배열의 길이가 로봇 핸드 모델의 길이와 다름. `<n>`은 넘긴 값의 개수, `<count>`는 아래 표의 [`HandDescription`](07_cpp_api_reference/types_description.md#handdescription) 필드 값이고, 빈 vector도 이 번호입니다. 예를 들어 `cannot set command: target has 21 values, expected 16`은 [`fk_actuator_to_joint()`](07_cpp_api_reference/hand_kinematics.md#fk_actuator_to_joint)가 반환한 joint 21개를 joint 명령의 `target` 필드에 그대로 넣은 경우입니다
- 상태: [`set_command()`](07_cpp_api_reference/hand.md#handset_command)는 lifecycle과 무관하게 길이를 먼저 검사해 이 번호를 던지고, 직전 명령을 계속 보내며, `rejected_command_count` 필드를 늘리지 않습니다. 설정 함수는 기존 값을 유지하고, kinematics 함수는 결과를 받을 인자를 바꾸지 않습니다
- 조치: 배열을 [`Hand::get_description()`](07_cpp_api_reference/hand.md#handget_description)이 반환하는 길이로 만듭니다. 명령은 `JointPositionCommand command(hand.get_description());`처럼 만들면 길이가 맞습니다

| 메시지 | 배열 | `<count>` |
|---|---|---|
| `cannot set command` | joint 명령의 `target` | `active_joint_count` |
| `cannot set command` | actuator 명령의 `target` | `actuator_count` |
| `cannot clamp command` | `clamp(description)`을 호출한 joint 명령의 `target` | `active_joint_count` |
| `cannot set max effort` | `set_max_effort()`에 넘긴 `limit` | `actuator_count` |
| `cannot set controller config` | `JointImpedanceConfig`의 `stiffness` | `active_joint_count` |
| `cannot compute kinematics: encoder` | `fk_actuator_to_joint()`에 넘긴 `encoder` | `actuator_count` |
| `cannot compute kinematics: active_joint` | `ik_joint_to_actuator()`에 넘긴 `active_joint` | `active_joint_count` |

```text
[E110] cannot read tactile: <area> has <size> taxels, asked for <index>
```

- 원인: [`TactileState`](07_cpp_api_reference/types_state.md#tactilestate)에서 꺼낸 영역의 taxel 수 이상인 인덱스로 값을 읽음. `<area>`는 [`TactileArea`](07_cpp_api_reference/types_description.md#enum-tactilearea) 이름, `<size>`는 그 영역의 taxel 수입니다. 로봇 핸드에 없는 영역은 taxel 수가 0이므로 어느 인덱스로 읽어도 이 번호입니다
- 조치: 인덱스를 그 영역의 `size()`보다 작게 하거나, 범위 for문으로 그 영역의 값을 모두 읽습니다

## 3. E2xx 호출 순서

현재 상태에서 할 수 없는 호출입니다. E203을 뺀 나머지는 호출이 아무것도 바꾸지 않습니다. 현재
lifecycle은 [`get_lifecycle()`](07_cpp_api_reference/hand.md#handget_lifecycle)로 확인하고, 상태별로
허용되는 호출은 [6.2.2 상태 전이 호출](06_cpp_usage_guide.md#22-상태-전이-호출)의 표를 보십시오.

---

```text
[E201] cannot connect hand: already connected
```

- 원인: `Running` 상태에서 [`connect()`](07_cpp_api_reference/hand.md#handconnect)를 호출함. `Connected` 상태에서는 아무것도 하지 않고 성공합니다
- 조치: 다시 연결하려면 [`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect) 뒤에 `connect()`를 호출합니다

```text
[E202] cannot <action>: not connected
```

- 원인: `Disconnected` 상태에서 [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault)·[`run()`](07_cpp_api_reference/hand.md#handrun)·[`stop()`](07_cpp_api_reference/hand.md#handstop)·[`home()`](07_cpp_api_reference/hand.md#handhome)·[`set_command()`](07_cpp_api_reference/hand.md#handset_command)·[`set_tactile_bias()`](07_cpp_api_reference/hand.md#handset_tactile_bias)·[`reset_tactile_bias()`](07_cpp_api_reference/hand.md#handreset_tactile_bias)를 호출함
- 조치: `connect()`를 먼저 호출합니다

```text
[E203] cannot <action>: interrupted by <call>
```

- 원인: `connect()`·`clear_fault()`·`run()`·`home()`이 기다리는 동안 다른 스레드가 `stop()`·`disconnect()`를 호출하거나 hand를 파기함. `<call>`은 `stop()`·`disconnect()`·`destroy()` 중 끊은 호출입니다. `auto_home` 값이 `true`이면 `run()`도 `cannot home hand`로 시작하는 이 메시지를 던집니다
- `connect()`가 끊긴 경우: `lifecycle` 값은 `Disconnected`입니다
- `clear_fault()`가 끊긴 경우: `Connected` 상태에서 호출했으면 `Connected`, `Faulted` 상태에서 호출했으면 이 번호를 원인으로 한 `Faulted` 상태입니다
- `run()`·`home()`이 끊긴 경우: SDK가 quick stop을 확인한 뒤 `Connected` 상태가 됩니다
- 조치: 끊은 호출이 끝난 뒤 필요하면 같은 함수를 다시 호출합니다

```text
[E204] cannot set command: not running
```

- 원인: `Connected` 상태에서, 또는 `run()`이 enable을 확인하기 전에 `set_command()`를 호출함
- 조치: `run()`이 성공한 뒤에 다시 보냅니다

```text
[E205] cannot set command: not homed
```

- 원인: homing이 성공하기 전에 [`Idle`](07_cpp_api_reference/types_command.md#idle)이 아닌 명령을 보냄
- 조치: `home()`이 성공한 뒤에 다시 보냅니다

```text
[E206] cannot clear fault: running
```

- 원인: `Running` 상태에서 `clear_fault()`를 호출함
- 조치: `stop()`으로 `Connected` 상태가 된 뒤 호출합니다

```text
[E207] cannot use hand: hand is destroyed
```

- 원인: 파기한 hand를 호출함. [`destroy()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy)·`destroy_all()`이 이미 끝났거나 다른 스레드에서 진행 중인 경우, 또는 manager가 handle보다 먼저 소멸한 경우입니다
- 조치: 파기한 handle은 쓰지 않습니다. 필요하면 [`create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate)로 새로 만들고, manager를 handle보다 나중에 소멸시킵니다

## 4. E3xx CAN 설정

`connect()`나 `Faulted` 상태에서 호출한 `clear_fault()`가 CAN interface를 열지 못했을 때 나옵니다. 원인을 해결한 뒤
실패한 함수를 다시 호출하십시오.

- `connect()`가 실패한 경우: `lifecycle` 값은 `Disconnected`로 남습니다.
- `clear_fault()`가 실패한 경우: 이 번호를 원인으로 한 `Faulted` 상태로 남고, 메시지는 `cannot clear fault`로
  시작합니다.

---

```text
[E301] cannot connect hand: CAN interface '<name>' not found
```

- 원인: 그런 이름의 네트워크 interface가 없음. 이름이 틀렸거나 CAN adapter가 연결되어 있지 않은 경우입니다
- 조치: `ip link`로 이름을 확인하고 [`HandConfig`](07_cpp_api_reference/types_config.md#handconfig)의 `interface_name` 필드와 맞춥니다

```text
[E302] cannot connect hand: permission denied opening CAN socket on '<name>'
```

- 원인: OS가 CAN socket을 열지 못하게 막음. CAN socket을 여는 데에는 root 권한이 필요하지 않으므로, process를 실행하는 환경(container, AppArmor·SELinux 같은 보안 정책)이 막는 경우입니다
- 조치: 실행 환경이 CAN socket을 허용하는지 확인합니다

```text
[E303] cannot connect hand: CAN not supported by the kernel
```

- 원인: kernel의 CAN 모듈(`can`, `can_raw`)을 load하지 못함
- 조치: `sudo modprobe can can_raw`를 실행합니다. 직접 빌드한 kernel이면 [3.2.5 Kernel 빌드 옵션 설정](03_real_time_kernel_setup.md#25-kernel-빌드-옵션-설정)의 `CONFIG_CAN`·`CONFIG_CAN_RAW`를 확인합니다

```text
[E304] cannot connect hand: kernel or interface '<name>' is not configured for CAN-FD (CAN_RAW_FD_FRAMES)
```

- 원인: kernel이 CAN socket의 CAN FD 옵션(`CAN_RAW_FD_FRAMES`)을 받아들이지 않음
- 조치: [4.1.4 연결 확인](04_can_fd_setup.md#14-연결-확인)의 명령어로 interface가 CAN FD(`<FD>`)로 설정되어 있는지 확인합니다

```text
[E305] cannot connect hand: CAN interface '<name>' is down
```

- 원인: interface가 DOWN 상태
- 조치: [4.1.3 Interface 활성화](04_can_fd_setup.md#13-interface-활성화)의 절차로 interface를 `up` 상태로 전환합니다

```text
[E306] cannot connect hand: CAN interface '<name>' could not be opened (<reason>)
```

- 원인: 위의 경우가 아닌 이유로 interface를 열지 못함. `<reason>`은 OS가 반환한 오류 설명입니다
- 조치: [CAN FD 설정](04_can_fd_setup.md#1-interface-설정)의 절차로 interface를 다시 `up` 상태로 전환합니다

```text
[E307] cannot connect hand: another master is commanding this hand on <name>
```

- 원인: 다른 프로그램이 이 로봇 핸드에 명령을 보내고 있음. 같은 컴퓨터의 프로그램일 수도 있고, 같은 CAN bus에 연결된 다른 컴퓨터일 수도 있습니다
- 조치: 다른 프로그램을 끝내고 실패한 함수를 다시 호출합니다

## 5. E4xx 통신

이 범위는 PC와 로봇 핸드 사이의 통신이 끊겼다는 뜻입니다. 먼저 다음을 확인하십시오.

1. 로봇 핸드 전원이 켜져 있는지
2. CAN cable이 연결되어 있는지
3. [4.1.4 연결 확인](04_can_fd_setup.md#14-연결-확인)의 명령어로 interface가 CAN FD(`<FD>`)로 설정되어 있는지. 아니면 [4.1.3 Interface 활성화](04_can_fd_setup.md#13-interface-활성화)대로 다시 `up` 상태로 전환
4. `interface_name`·`hand_side` 필드가 실제로 연결된 로봇 핸드와 맞는지. SDK는 `hand_side` 필드로 정한 쪽의 프레임만 받습니다

통신을 복구한 뒤 번호별로 적힌 호출을 다시 하십시오.

> [!WARNING]
> 통신이 끊긴 동안에는 SDK가 quick stop을 보낼 수 없으므로, 로봇 핸드 전원이 켜져 있으면 actuator가
> 마지막으로 받은 명령을 그대로 유지합니다.

---

```text
[E401] cannot connect hand: no data received from <name> within 10 s
[E401] cannot connect hand: no <frames> frames from <name> within 10 s
```

- 원인: `connect()`가 10초 안에 필요한 프레임을 받지 못함. 첫 줄은 이 로봇 핸드의 프레임을 하나도 받지 못한 경우, 둘째 줄은 일부 프레임만 받은 경우이고 `<frames>`는 오지 않은 프레임 이름입니다. 기다리는 동안 1초마다 `waiting for the hand on <name> (<n> s)` 줄이 info level로 남습니다
- 필요한 프레임은 [`ConnectionMode`](07_cpp_api_reference/types_config.md#enum-connectionmode)와 tactile safety policy로 정해집니다. 기본값(`HandAndTactile`, `Safe`)에서는 actuator 프레임 4개와 tactile 프레임 8개가 모두 와야 합니다
- `connect()`가 실패한 경우: `lifecycle` 값은 `Disconnected`로 남습니다. 원인을 해결한 뒤 `connect()`를 다시 호출합니다
- `clear_fault()`가 실패한 경우: 메시지는 `cannot clear fault`로 시작하고, `lifecycle` 값은 이 번호를 원인으로 한 `Faulted`로 남습니다. `clear_fault()`를 다시 호출합니다
- tactile 센서가 없거나 끈 로봇 핸드: `connection_mode`를 `HandOnly`로 두거나 `tactile_safety_policy`를 `LooseSafe`로 둡니다

```text
[E402] cannot stop hand: quick stop not confirmed (CAN communication failed)
[E402] hand faulted (quick stop not confirmed)
```

- 원인: quick stop을 보냈지만 통신이 실패해 1000 ms 안에 확인하지 못함. 둘째 줄은 같은 순간에 log에 남는 critical 줄입니다
- 상태: `Faulted`가 되고 `error_code` 필드 값은 `402`입니다. 확인하지 못한 actuator의 `issue`는 `StopUnconfirmed`입니다
- `stop()`이 실패한 경우: 위 메시지를 던집니다. 통신을 복구한 뒤 `clear_fault()`를 호출하고, 바로 복구할 수 없으면 로봇 핸드 전원을 내립니다
- `disconnect()`가 실패한 경우: 연결은 끊기고 `lifecycle` 값은 `Disconnected`가 된 뒤, `cannot disconnect hand`로 시작하는 같은 메시지를 던집니다
- `run()`·`home()`이 실패해 SDK가 정지시키다 이 일이 생긴 경우: 원래 실패 메시지 뒤에 `, then quick stop not confirmed (CAN communication failed)`가 붙고 번호는 E402입니다

```text
[E403] communication lost (no <frames>)
```

- 원인: 제어·통신 루프가 actuator 프레임 하나를 100 ms 동안 받지 못해 `lifecycle` 값을 `Faulted`로 바꿈. `Connected`와 `Running` 모두에서 일어납니다. `<frames>`는 끊긴 프레임 이름입니다. tactile safety policy가 `StrictSafe`이면 `Running`에서 tactile 프레임이 끊겨도 같은 줄이 남습니다
- 상태: `Faulted`이고 `error_code` 필드 값은 `403`입니다. 로봇 핸드 전원이 켜진 채 actuator 프레임이 끊겼으면 SDK는 로봇 핸드에 아무것도 보내지 않습니다
- 조치: 통신을 복구한 뒤 `clear_fault()`를 호출합니다

log 줄의 `no <frames>` 뒤에 `, last RX error: conflicting command`가 붙으면, 연결한 뒤 다른 프로그램이 같은
로봇 핸드에 명령을 보낸 적이 있다는 뜻입니다. 이번 끊김의 원인이라는 보장은 없습니다. 다른 프로그램을
끝낸 뒤 `clear_fault()`를 호출하십시오.

```text
[E403] cannot <action>: tactile frames lost (<frames>)
```

- 원인: `HandAndTactile`에서 tactile safety policy가 `Safe`나 `StrictSafe`일 때 `run()`이나 `home()`을 호출했는데 tactile 프레임이 끊겨 있음
- 상태: 호출은 아무것도 바꾸지 않고 `Connected`로 남습니다
- 조치: tactile 센서 연결을 확인한 뒤 다시 호출합니다. tactile 프레임 없이 운전하려면 `tactile_safety_policy`를 `LooseSafe`로 둡니다

```text
[E404] CAN TX failed (errno <number>: <text>)
```

- 원인: 송신이 실패해 제어·통신 루프가 `lifecycle` 값을 `Faulted`로 바꿈. `(errno …)`는 OS가 반환한 오류이고 없을 수도 있습니다. 송신 큐가 일시적으로 찬 경우는 실패로 보지 않습니다
- 상태: `Faulted`이고 `error_code` 필드 값은 `404`입니다. SDK는 이 뒤로 로봇 핸드에 아무것도 보내지 않습니다
- 조치: 통신을 복구한 뒤 `clear_fault()`를 호출합니다

## 6. E5xx Actuator

통신은 정상이지만 actuator가 응답하지 않거나, 오류를 보고하거나, 요청을 끝내지 못했을 때 나옵니다.
[`get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics)의 `actuator_health` 필드에서
actuator마다의 `issue`와 `actuator_error_code`를 확인하고([13.9 Actuator 오류 코드와 issue](#9-actuator-오류-코드와-issue)),
번호별로 적힌 호출을 다시 하십시오.

---

```text
[E501] cannot <action>: actuators not responding (<list>)
```

- 원인: `run()`·`home()`·`clear_fault()`를 호출했는데, 연결 뒤 1초가 지나도 데이터를 한 번도 보내지 않은 actuator가 있음. `<list>`는 actuator 인덱스를 쉼표로 이은 값이고, 그 actuator의 `issue`는 `NoResponse`입니다. 연결 1초 뒤에도 같은 actuator가 `actuators not responding or still booting: <list>` warn 줄로 남습니다
- 상태: 호출은 아무것도 바꾸지 않습니다. `clear_fault()`가 `Faulted`에서 실패하면 이 번호를 원인으로 한 `Faulted`로 남습니다
- 조치: 로봇 핸드 전원을 켠 직후라면 잠시 뒤 다시 호출합니다. 고장 난 actuator를 빼고 쓰려면 [`HandConfig`](07_cpp_api_reference/types_config.md#handconfig)의 `disabled_actuators` 필드에 넣고 hand를 다시 만듭니다

```text
[E502] cannot <action>: actuator errors (<list>)
```

- 원인: `run()`이나 `home()`을 호출했는데, hand safety policy가 허용하지 않는 오류를 보고한 actuator가 있음. `<list>`는 `2 OverCurrentError`처럼 인덱스와 오류 이름을 쉼표로 이은 값입니다. `LooseSafe`는 모든 오류를, `Safe`는 `UnderVoltageError`만 허용하고, `StrictSafe`는 아무것도 허용하지 않습니다
- 상태: 호출은 아무것도 바꾸지 않고 `Connected`로 남습니다
- 조치: 원인을 해결한 뒤 `clear_fault()`로 오류를 해제하고 다시 호출합니다

```text
[E503] cannot run hand: actuators did not reach operation enabled within 4000 ms
```

- 원인: 오류가 없는 actuator가 4000 ms 안에 모두 enable되지 않음. enable되지 않은 actuator의 `issue`는 `EnableTimeout`입니다
- 상태: SDK가 quick stop을 확인한 뒤 `Connected`가 됩니다
- 조치: [`run()`](07_cpp_api_reference/hand.md#handrun)을 다시 호출합니다

```text
[E504] homing failed at (<k>/6) <step>: <reason> (actuators <list>)
[E504] cannot home hand: homing failed at (<k>/6) <step> (actuators <list>)
```

- 원인: homing이 한 단계를 끝내지 못함. 첫 줄은 warn level log 줄, 둘째 줄은 예외입니다. `<list>`는 실패한 actuator 인덱스이고, 그 actuator의 `issue`에 실패한 단계가 남습니다(아래 표)
- 상태: `homing_state` 값이 `Failed`가 되고, SDK가 quick stop을 확인한 뒤 `Connected`가 됩니다. `auto_home` 값이 `true`이면 `run()`도 이 메시지를 던집니다
- 조치: 원인을 해결한 뒤 [`home()`](07_cpp_api_reference/hand.md#handhome)을 다시 호출합니다

| `<step>` | `<reason>` | `issue` |
|---|---|---|
| `(1/6) Enable` | `actuators did not reach operation enabled` | `HomingEnableTimeout` |
| `(2/6) Disable` | `actuators did not leave operation enabled` | `HomingDisableTimeout` |
| `(3/6) ReEnable` | `actuators did not re-enable with the homing flag cleared` | `HomingReEnableTimeout` |
| `(6/6) SetHome` | `actuators reported a homing error` | `HomingSetHomeError` |
| `(6/6) SetHome` | `actuators did not finish setting home` | `HomingSetHomeTimeout` |

`disabled_actuators` 필드에 넣지 않은 actuator는 모두 `(1/6) Enable` 단계에서 enable되어야 합니다.
응답하지 않는 actuator가 있으면 그 단계에서 실패하므로, 고장 난 actuator는 `disabled_actuators` 필드에
넣으십시오.

```text
[E505] cannot stop hand: actuators did not reach quick stop within 1000 ms
[E505] hand faulted (quick stop timed out)
```

- 원인: 통신은 정상이지만 actuator가 1000 ms 안에 quick stop 상태가 되지 않음. 둘째 줄은 같은 순간에 log에 남는 critical 줄입니다
- 상태: `Faulted`가 되고 `error_code` 필드 값은 `505`입니다. 확인하지 못한 actuator의 `issue`는 `StopUnconfirmed`입니다
- `stop()`이 실패한 경우: 위 메시지를 던집니다. `clear_fault()`를 호출하거나 로봇 핸드 전원을 내립니다
- `disconnect()`가 실패한 경우: 연결은 끊기고 `lifecycle` 값은 `Disconnected`가 된 뒤, `cannot disconnect hand`로 시작하는 같은 메시지를 던집니다
- `run()`·`home()`이 실패해 SDK가 정지시키다 이 일이 생긴 경우: 원래 실패 메시지 뒤에 `, then actuators did not reach quick stop within 1000 ms`가 붙고 번호는 E505입니다

> [!WARNING]
> quick stop을 확인하지 못한 채 끝나면 로봇 핸드가 마지막 명령을 그대로 유지할 수 있습니다.

```text
[E506] actuator errors not cleared in time, <n> actuator(s):
actuator <index> <error> for <ms> ms
```

- 원인: `Running` 상태에서 actuator가 오류를 보고하거나 오류 없이 enable이 풀린 뒤, 제한 시간 안에 오류가 해제되고 다시 enable되지 않음. 제한 시간은 100 ms이고, hand safety policy가 `Safe`일 때의 `UnderVoltageError`만 1000 ms입니다. critical 줄 아래에 그런 actuator가 한 줄씩 붙습니다
- 상태: `Faulted`이고 `error_code` 필드 값은 `506`입니다. 그 actuator의 `issue`는 `ErrorClearFailed`입니다
- 조치: 원인을 해결한 뒤 `clear_fault()`를 호출합니다. hand safety policy가 `LooseSafe`이면 제한 시간이 없습니다

```text
[E506] cannot clear fault: actuator errors not cleared (<list>)
```

- 원인: `clear_fault()`가 1초 안에 actuator 오류를 해제하지 못함. hand safety policy가 허용하는 오류만 남았으면 warn 줄을 남기고 성공합니다
- 상태: `Connected`에서 호출했으면 `Connected`로, `Faulted`에서 호출했으면 이 번호를 원인으로 한 `Faulted`로 남습니다. 남은 actuator의 `issue`는 `ErrorClearFailed`입니다
- 조치: 오류 원인을 해결한 뒤 `clear_fault()`를 다시 호출합니다

```text
[E507] actuator error limit reached (3 of 3), <n> actuator(s) in error:
actuator <index> <error>
```

- 원인: `Running` 상태에서 센 actuator 오류가 이번 운전에서 3번째가 됨. 새로 보고된 오류와, 오류 없이 enable이 풀린 것(`EnableLost`)을 각각 1번으로 셉니다. hand safety policy가 `Safe`이면 `UnderVoltageError`는 세지 않고, `LooseSafe`이면 아무것도 세지 않습니다. 그 전의 오류는 `actuator 2 OverCurrentError (0x2310), 1 of 3`처럼 warn 줄로 남습니다
- 상태: `Faulted`이고 `error_code` 필드 값은 `507`입니다. 그 순간 오류 상태인 actuator의 `issue`는 `ErrorLimitReached`입니다
- 조치: 원인을 해결한 뒤 `clear_fault()`를 호출합니다. 횟수는 `run()`이나 `home()`으로 운전을 시작할 때마다 0부터 셉니다

## 7. E6xx 제어·통신 루프

```text
[E601] cannot connect hand: failed to start SDK threads (<reason>)
```

- 원인: SDK의 스레드를 만들지 못함. `<reason>`은 OS가 반환한 오류입니다
- `connect()`가 실패한 경우: `lifecycle` 값은 `Disconnected`로 남습니다
- `clear_fault()`가 실패한 경우: 메시지는 `cannot clear fault`로 시작하고, `lifecycle` 값은 이 번호를 원인으로 한 `Faulted`로 남습니다
- 조치: process의 스레드·메모리 한도를 확인한 뒤 실패한 함수를 다시 호출합니다

```text
[E602] control loop terminated, quick stop sent without confirmation (<reason>)
```

- 원인: 제어·통신 루프가 예외로 끝남. SDK 내부 오류입니다
- 상태: `Faulted`이고 `error_code` 필드 값은 `602`입니다. SDK는 quick stop을 보내지만 확인하지는 못합니다
- 조치: `clear_fault()`를 호출합니다

## 8. E9xx 예상하지 못한 오류

```text
[E901] cannot <action>: unexpected failure (<detail>)
```

- 원인: 분류되지 않은 예외. SDK 내부 오류입니다. `<action>`은 실패한 호출이고, `<detail>`은 예외의 내용입니다. 내용을 알 수 없으면 `unknown exception`으로 적힙니다

```text
[E902] cannot <action>: <reason>
```

- 원인: SDK 내부 상태가 예상과 다름. SDK 내부 오류입니다. `<reason>`의 예는 `CAN transport already open on '<name>'`, `the link did not settle`, `the stop was neither confirmed nor timed out`이고, 원인이 기록되지 않은 `Faulted`에서는 괄호 없는 `hand faulted`입니다

## 9. Actuator 오류 코드와 issue

[`get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics)의 `actuator_health` 필드는
actuator마다 `enabled`·`issue`·`actuator_error_code` 필드를 갖습니다. 예외를 던지지 않아도 값이 남으므로
이 값도 함께 기록하십시오. 배열 전체를 훑는 예제는 [6.8.1 Actuator 오류](06_cpp_usage_guide.md#81-actuator-오류)에
있습니다.

### 9.1 Actuator 오류 코드

`actuator_error_code` 필드는 actuator가 스스로 보고한 오류입니다. 값은
[`ActuatorErrorCode`](07_cpp_api_reference/types_diagnostics.md#enum-actuatorerrorcode) enum이고, `None`이면 그
actuator에 오류가 없습니다. 오류가 생기는 순간 `actuator <index> <name> (0x<code>)` warn 줄이 남고, 해제되면
`actuator <index> error cleared` info 줄이 남습니다.

| 값 | 코드 |
|---|---|
| `OverVoltageError` · `UnderVoltageError` | `0x3210` · `0x3220` |
| `OverCurrentError` · `OverLoadError` | `0x2310` · `0xFF02` |
| `OverTemperatureError` | `0x4210` |
| `CurrentDetectionError` | `0x5210` |
| `FollowingError` · `SpeedError` | `0x8611` · `0x7310` |
| `CommunicationError` | `0x7500` |
| `HallSensorError` | `0xFF01` |
| `PositiveLimitSwitchError` · `NegativeLimitSwitchError` | `0xFF03` · `0xFF04` |
| `EmergencySwitchError` · `Sto1Error` · `Sto2Error` | `0xFF05` · `0xFF06` · `0xFF07` |
| `SerialEncoderChannelAError` · `SerialEncoderChannelBError` | `0xFF24` · `0xFF26` |
| `SerialEncoderChannelADisconnectedError` · `SerialEncoderChannelBDisconnectedError` | `0xFF25` · `0xFF27` |
| 표에 없는 값 | actuator가 보낸 code가 그대로 들어옴. `to_string()`은 `"Unknown"`을 반환하고, log 줄에는 `Unknown (0x<code>)`로 적힘 |

### 9.2 Actuator issue

`issue` 필드는 SDK가 그 actuator에 대해 기록한 문제입니다. 값은
[`ActuatorIssue`](07_cpp_api_reference/types_diagnostics.md#enum-actuatorissue) enum이고, `connect()`·`run()`·
`home()`·`clear_fault()`를 시작할 때 `None`으로 지워집니다. `NoResponse`만은 그 상태가 계속되는 동안 남습니다.

| 값 | 기록되는 때 | 번호 |
|---|---|---|
| `NoResponse` | 연결 뒤 1초가 지나도 데이터를 한 번도 보내지 않음 | [E501](#6-e5xx-actuator) |
| `EnableTimeout` | `run()`이 4000 ms 안에 enable시키지 못함 | [E503](#6-e5xx-actuator) |
| `ErrorLimitReached` | 운전 중 오류 횟수가 한도에 닿은 순간 오류 상태였음 | [E507](#6-e5xx-actuator) |
| `StopUnconfirmed` | quick stop을 확인해 주지 않음 | [E402](#5-e4xx-통신)·[E505](#6-e5xx-actuator) |
| `HomingEnableTimeout` · `HomingDisableTimeout` · `HomingReEnableTimeout` | homing 1~3단계가 제한 시간 안에 끝나지 않음 | [E504](#6-e5xx-actuator) |
| `HomingSetHomeError` · `HomingSetHomeTimeout` | homing 6단계에서 오류를 보고했거나 제한 시간 안에 끝나지 않음 | [E504](#6-e5xx-actuator) |
| `ErrorClearFailed` | 운전 중 제한 시간 안에, 또는 `clear_fault()`가 오류를 해제하지 못함 | [E506](#6-e5xx-actuator) |
