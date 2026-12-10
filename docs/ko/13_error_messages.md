[← AIDIN Hand Gen2 SDK](../../README.ko.md) | [English](../en/13_error_messages.md) | 한국어

# 오류 메시지와 조치

SDK가 예외와 log에 붙이는 error code(`E401` 등)로 원인과 조치를 찾는 문서입니다. 호출 순서와 배경은
[C++ 사용 가이드](06_cpp_usage_guide.md), 심볼과 필드는 [API 레퍼런스](07_cpp_api_reference.md)에 있습니다.
log를 남기고 출력하는 방법은 [C++ 로깅](08_cpp_logging.md)을 보십시오.

## 목차

&nbsp;&nbsp;[**1. 메시지 읽는 법**](#1-메시지-읽는-법)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[1.1 메시지 형식](#11-메시지-형식)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[1.2 Error code 범위](#12-error-code-범위)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[1.3 Faulted에서 거부된 호출](#13-faulted에서-거부된-호출)<br>
&nbsp;&nbsp;[**2. E1xx 인자와 설정**](#2-e1xx-인자와-설정)<br>
&nbsp;&nbsp;[**3. E2xx 호출 순서**](#3-e2xx-호출-순서)<br>
&nbsp;&nbsp;[**4. E3xx CAN 설정**](#4-e3xx-can-설정)<br>
&nbsp;&nbsp;[**5. E4xx 통신**](#5-e4xx-통신)<br>
&nbsp;&nbsp;[**6. E5xx 액추에이터**](#6-e5xx-액추에이터)<br>
&nbsp;&nbsp;[**7. E6xx 제어·통신 루프**](#7-e6xx-제어통신-루프)<br>
&nbsp;&nbsp;[**8. E9xx 예상하지 못한 오류**](#8-e9xx-예상하지-못한-오류)<br>
&nbsp;&nbsp;[**9. 액추에이터 error code와 issue**](#9-액추에이터-error-code와-issue)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.1 액추에이터 error code](#91-액추에이터-error-code)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[9.2 액추에이터 issue](#92-액추에이터-issue)

## 1. 메시지 읽는 법

### 1.1 메시지 형식

[`Exception`](07_cpp_api_reference/types_error.md#exception-클래스)의 `what()` 함수와 log의
오류 줄은 같은 모양입니다.

```text
[<side>] [E<code>] cannot <action>: <reason> (<detail>)    예외의 what(), 거부된 set_*() 호출의 log 줄
[<side>] [E<code>] <event> (<detail>)                      SDK가 log에만 남기는 사건
```

- 아래 error code별 메시지는 `[<side>]`를 빼고 error code부터 적습니다.
- `set_*()` 함수와 `reset_tactile_bias()` 함수는 거부하면 `false`를 반환하고 같은 메시지를 log에 남깁니다([8.5 Log 기록](08_cpp_logging.md#5-log-기록)).
- error code마다 원인·상태·조치를 적고, 함수마다 다르면 "`stop()` 함수가 실패한 경우"처럼 나눠 적습니다.
- `destroy()` 함수는 정지를 확인하지 못해도 예외를 던지지 않고 같은 메시지를 log에 남깁니다.

`Faulted` 상태가 된 사건과 애플리케이션 코드 밖에 원인이 있는 실패는 SDK가 log 파일에 그 순간의
Diagnostics 표를 함께 남깁니다. 표를 읽는 법은 [8.5 Log 기록](08_cpp_logging.md#5-log-기록)에 있습니다.

### 1.2 Error code 범위

백의 자리가 원인을 확인할 곳을 나타냅니다.

| error code | 확인할 곳 |
|---|---|
| E1xx | 함수에 전달한 인자나 `HandConfig` 설정 값의 오류 |
| E2xx | 호출 순서. 현재 lifecycle에서 허용되지 않는 호출 |
| E3xx | PC의 CAN 설정. CAN interface 열기 실패 |
| E4xx | 통신. 로봇 핸드 데이터의 수신 중단이나 송신 실패 |
| E5xx | 액추에이터. 무응답, 오류 보고, 요청한 상태에 도달 실패 |
| E6xx | SDK의 제어·통신 루프 |
| E9xx | 예상하지 못한 오류. SDK 내부 오류 |

E3xx·E401·E403·E404는 케이블, 전원, CAN interface 같은 통신 경로의 실패이고, 원인을 해결한 뒤 다시 시도해 복구할 수
있으므로 [`can_reconnect()`](07_cpp_api_reference/types_error.md#can_reconnect-함수) 함수가 `true`를 반환합니다.

error code별 조치로 해결되지 않거나 같은 오류가 반복되면 SDK log와 애플리케이션이 남긴 `what()` 함수의 문자열을 함께
첨부해 문의해 주십시오. SDK 내부 오류라고 적힌 error code는 바로 문의해 주십시오. 보고 채널은
[빌드와 설치](05_sdk_build_and_install.md)에 있는 issue 트래커입니다.

### 1.3 Faulted에서 거부된 호출

`lifecycle` 필드가 `Faulted`이면 상태 전이 함수 중에서는 [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) 함수와
[`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect)만 허용됩니다. 다른 상태 전이 함수와
[`set_command()`](07_cpp_api_reference/hand.md#handset_command)·
[`set_tactile_bias()`](07_cpp_api_reference/hand.md#handset_tactile_bias)·
[`reset_tactile_bias()`](07_cpp_api_reference/hand.md#handreset_tactile_bias) 함수는 로봇 핸드를 `Faulted` 상태로 만든 사건의 error code로 거부됩니다. 상태 전이
함수는 이 error code를 던지고, 나머지 세 함수는 `false`를 반환하며 같은 메시지를 log에 남깁니다.

```text
[E<code>] cannot <action>: hand faulted (<event>)
```

- 원인: error code와 괄호 안은 `Faulted` 상태로 만든 사건입니다. 같은 error code가 [`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics-구조체)의 `error_code` 필드에 있습니다
- 상태: `Faulted`로 남습니다
- 조치: `E<code>` error code의 조치를 따른 뒤 `clear_fault()` 함수를 호출합니다

| `<event>` | error code |
|---|---|
| `another master commanding this hand` | [E307](#4-e3xx-can-설정) |
| `stop not confirmed` | [E402](#5-e4xx-통신) |
| `communication lost` | [E403](#5-e4xx-통신) |
| `CAN TX failed` | [E404](#5-e4xx-통신) |
| `stop timed out` | [E505](#6-e5xx-액추에이터) |
| `actuator errors not cleared: <list>` | [E506](#6-e5xx-액추에이터) |
| `actuator error limit reached: <list>` | [E507](#6-e5xx-액추에이터) |
| `control loop terminated` | [E602](#7-e6xx-제어통신-루프) |
| `fault clear failed` | 실패한 `clear_fault()` 함수의 error code(E3xx·E401·E501 등) |

`<list>`는 `2 OverCurrentError`처럼 액추에이터 인덱스와 오류 이름을 쉼표로 이은 값입니다. 원인이 기록되지
않은 `Faulted` 상태에서는 E902와 괄호 없는 `hand faulted`로 거부됩니다. E902는 SDK 내부 오류입니다.

## 2. E1xx 인자와 설정

E1xx로 실패한 호출은 상태를 변경하지 않습니다. 값을 고쳐 다시 호출하십시오.

- `cannot create HandConfig`로 시작하는 E101~E103은 [`HandConfig`](07_cpp_api_reference/types_config.md#handconfig-구조체) 생성자가 던지며 log에는 남지 않습니다.
- `cannot set`으로 시작하는 E105~E109, E112, E113은 예외가 아니라 warn level log 줄로 나옵니다. 그 함수는 `false`를
  반환하고 직전 명령이나 기존 설정을 유지합니다([5.2.2 값에 따른 거부](06_cpp_usage_guide.md#522-값에-따른-거부)).

---

```text
[E101] cannot create HandConfig: interface_name must not be empty
```

- 원인: 생성자의 첫 인자가 빈 문자열

```text
[E102] cannot create HandConfig: hand_side must be HandSide::Left or HandSide::Right
```

- 원인: `hand_side` 값이 열거형 범위 밖

```text
[E103] cannot create HandConfig: hand_model must be HandModel::Gen2 or HandModel::Gen2B
[E103] cannot create hand: hand_model must be HandModel::Gen2 or HandModel::Gen2B
[E103] cannot get description: hand_model must be HandModel::Gen2 or HandModel::Gen2B
[E103] cannot compute kinematics: hand_model must be HandModel::Gen2 or HandModel::Gen2B
```

- 원인: `HandConfig` 생성자, [`create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate), [`get_description()`](07_cpp_api_reference/types_description.md#get_description-함수), [kinematics 함수](07_cpp_api_reference/hand_kinematics.md)에 전달한 `hand_model` 값이 열거형 범위 밖
- 조치: 문자열에서 바꿀 때는 [`parse_hand_model()`](07_cpp_api_reference/types_description.md#parse_hand_model-함수) 함수를 사용합니다

```text
[E104] cannot <action>: connection mode is tactile only
```

- 원인: `connection_mode` 필드가 `ConnectionMode::TactileOnly`인 hand에서 [`run()`](07_cpp_api_reference/hand.md#handrun) 함수나 [`home()`](07_cpp_api_reference/hand.md#handhome) 함수를 호출함
- 조치: 액추에이터를 제어하려면 [`ConnectionMode`](07_cpp_api_reference/types_config.md#connectionmode-열거형) 열거형을 `TactileIncluded`나 `TactileExcluded`로 바꾼 `HandConfig` 구조체로 hand를 다시 만듭니다

```text
[E105] cannot set max effort: limit contains NaN/Inf
```

- 원인: [`set_max_effort()`](07_cpp_api_reference/hand.md#handset_max_effort) 인자에 NaN이나 Inf가 있음. SDK는 범위 밖의 값을 거부하지 않고 `[0, 2000]` 범위로 제한합니다

```text
[E106] cannot set controller config: joint position cutoff_freq and deadband must be finite and >= 0
```

- 원인: [`JointPositionConfig`](07_cpp_api_reference/types_config.md#jointpositionconfig-구조체) 구조체의 `cutoff_freq`·`deadband` 값 중 하나가 non-finite이거나 음수

```text
[E107] cannot set controller config: joint impedance stiffness must be finite and in [0, 1]
```

- 원인: [`JointImpedanceConfig`](07_cpp_api_reference/types_config.md#jointimpedanceconfig-구조체) 구조체의 `stiffness` 배열에 non-finite이거나 `[0, 1]` 밖의 값이 있음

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

- 원인: 전달한 배열의 길이가 로봇 핸드 모델의 길이와 다름. 빈 vector도 이 error code입니다. `<count>`는 아래 표의 [`HandDescription`](07_cpp_api_reference/types_description.md#handdescription-구조체) 필드 값입니다
- 상태: [`set_command()`](07_cpp_api_reference/hand.md#handset_command)와 설정 함수는 요청을 거부하고 `false`를 반환합니다. `set_command()`는 `rejected_command_count` 필드를 늘리지 않습니다. `clamp()`와 kinematics 함수는 이 error code를 던지고 결과를 받을 인자에 값을 쓰지 않습니다
- 조치: 배열을 [`Hand::get_description()`](07_cpp_api_reference/hand.md#handget_description) 함수가 반환하는 길이로 만듭니다. 명령은 `JointPositionCommand command(hand.get_description());`처럼 만들면 길이가 맞습니다

| 메시지 | 배열 | `<count>` |
|---|---|---|
| `cannot set command` | 관절 명령의 `target` | `active_joint_count` |
| `cannot set command` | 액추에이터 명령의 `target` | `actuator_count` |
| `cannot clamp command` | `clamp(description)`을 호출한 관절 명령의 `target` | `active_joint_count` |
| `cannot set max effort` | `set_max_effort()`에 전달한 `limit` | `actuator_count` |
| `cannot set controller config` | `JointImpedanceConfig`의 `stiffness` | `active_joint_count` |
| `cannot compute kinematics: encoder` | [`fk_actuator_to_joint()`](07_cpp_api_reference/hand_kinematics.md#fk_actuator_to_joint-함수)에 전달한 `encoder` | `actuator_count` |
| `cannot compute kinematics: active_joint` | [`ik_joint_to_actuator()`](07_cpp_api_reference/hand_kinematics.md#ik_joint_to_actuator-함수)에 전달한 `active_joint` | `active_joint_count` |

```text
[E110] cannot read tactile: <area> has <size> taxels, asked for <index>
```

- 원인: [`TactileState`](07_cpp_api_reference/types_state.md#tactilestate-클래스) 클래스에서 꺼낸 영역의 taxel 수 이상인 인덱스로 값을 읽음. 로봇 핸드에 없는 영역은 taxel 수가 0입니다
- 조치: 인덱스를 그 영역의 `size()`보다 작게 합니다

```text
[E111] cannot <action>: hand_model is <configured>, the hand reports <reported>
```

- 원인: 로봇 핸드가 알려 준 모델이 [`HandConfig`](07_cpp_api_reference/types_config.md#handconfig-구조체)의 `hand_model` 필드와 다름
- 상태: 연결은 끊기고 `connect()`는 `Disconnected` 상태로 남습니다. `Faulted` 상태에서 호출한 `clear_fault()` 함수는 이 error code를 원인으로 `Faulted` 상태로 남습니다
- 조치: `hand_model` 필드를 로봇 핸드의 모델로 바꾼 `HandConfig` 구조체로 hand를 다시 만듭니다

```text
[E112] cannot set command: target contains NaN/Inf or a value out of range
```

- 원인: `set_command()` 함수에 전달한 명령의 `target` 필드에 NaN이나 Inf가 있거나, [`ActuatorPositionCommand`](07_cpp_api_reference/types_command.md#actuatorpositioncommand-구조체)의 `target` 필드에 `int32` 범위 밖의 값이 있음
- 상태: `set_command()` 함수는 `false`를 반환하고 직전 명령을 계속 송신합니다. [`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics-구조체) 구조체의 `rejected_command_count` 필드가 1 증가합니다
- 조치: `target` 필드를 [검사](07_cpp_api_reference/types_command.md#검사)의 조건에 맞춥니다

```text
[E113] cannot set workspace clamp: mode is not a WorkspaceClamp value
```

- 원인: [`set_workspace_clamp()`](07_cpp_api_reference/hand.md#handset_workspace_clamp) 함수에 [`WorkspaceClamp`](07_cpp_api_reference/types_config.md#workspaceclamp-열거형) 열거형에 정의되지 않은 값을 전달함
- 상태: `set_workspace_clamp()` 함수는 `false`를 반환하고 기존 방식을 유지합니다
- 조치: `WorkspaceClamp::Nearest`나 `WorkspaceClamp::PreserveFlexion`을 전달합니다

## 3. E2xx 호출 순서

현재 상태에서 할 수 없는 호출입니다. E2xx로 실패한 호출은 상태를 변경하지 않습니다. 현재 lifecycle은
[`get_lifecycle()`](07_cpp_api_reference/hand.md#handget_lifecycle)로 확인하고, 상태별로 허용되는 호출은
[6.2.2 상태 전이 호출](06_cpp_usage_guide.md#22-상태-전이-호출)의 표를 보십시오.

---

```text
[E201] cannot connect hand: already connected
```

- 원인: `Running` 상태에서 [`connect()`](07_cpp_api_reference/hand.md#handconnect) 함수를 호출함. `Connected` 상태에서는 상태 전이 없이 즉시 반환합니다
- 조치: 다시 연결하려면 [`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect) 뒤에 `connect()` 함수를 호출합니다

```text
[E202] cannot <action>: not connected
```

- 원인: `Disconnected` 상태에서 [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault)·[`run()`](07_cpp_api_reference/hand.md#handrun)·[`stop()`](07_cpp_api_reference/hand.md#handstop)·[`home()`](07_cpp_api_reference/hand.md#handhome)·[`set_command()`](07_cpp_api_reference/hand.md#handset_command)·[`set_tactile_bias()`](07_cpp_api_reference/hand.md#handset_tactile_bias)·[`reset_tactile_bias()`](07_cpp_api_reference/hand.md#handreset_tactile_bias) 함수를 호출함
- 조치: `connect()` 함수를 먼저 호출합니다

```text
[E204] cannot set command: not running
```

- 원인: `Connected` 상태에서, 또는 `run()` 함수가 enable을 확인하기 전에 `set_command()` 함수를 호출함
- 상태: `set_command()` 함수는 명령을 거부하고 `false`를 반환합니다
- 조치: `run()` 함수가 성공한 뒤에 명령을 다시 전달합니다

```text
[E205] cannot set command: not homed
```

- 원인: 호밍이 성공하기 전에 명령을 보냄
- 상태: `set_command()` 함수는 명령을 거부하고 `false`를 반환합니다
- 조치: `home()` 함수가 성공한 뒤에 명령을 다시 전달합니다

```text
[E206] cannot clear fault: running
```

- 원인: `Running` 상태에서 `clear_fault()` 함수를 호출함
- 조치: `stop()`으로 `Connected` 상태가 된 뒤 호출합니다

```text
[E207] cannot use hand: hand is destroyed
```

- 원인: 파기한 hand를 호출함. [`destroy()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy)·`destroy_all()` 함수가 이미 끝났거나 다른 스레드에서 진행 중인 경우, 또는 manager가 핸들보다 먼저 소멸한 경우입니다
- 상태: `set_*()` 함수와 `reset_tactile_bias()`는 `false`를 반환합니다. 나머지 함수는 이 error code를 던집니다
- 조치: 파기한 핸들은 사용하지 않습니다. 필요하면 [`create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate) 함수로 새로 만들고, manager를 핸들보다 나중에 소멸시킵니다

## 4. E3xx CAN 설정

E3xx는 `connect()`나 `Faulted` 상태에서 호출한 `clear_fault()` 함수가 CAN interface를 열지 못했을 때 나옵니다. 원인을 해결한 뒤
실패한 함수를 다시 호출하십시오. E307은 `run()`·`home()` 함수와 명령을 송신하는 중에도 나오며, 해당 항목에 따로 적었습니다.

- `connect()` 함수가 실패한 경우: `lifecycle` 값은 `Disconnected`로 남습니다.
- `clear_fault()` 함수가 실패한 경우: 이 error code를 원인으로 한 `Faulted` 상태로 남고, 메시지는 `cannot clear fault`로
  시작합니다.

---

```text
[E301] cannot connect hand: CAN interface '<name>' not found
```

- 원인: `<name>` 이름의 네트워크 interface가 없음. 이름이 틀렸거나 CAN 어댑터가 연결되어 있지 않은 경우입니다
- 조치: `ip link`로 이름을 확인하고 그 이름을 [`HandConfig`](07_cpp_api_reference/types_config.md#handconfig-구조체) 구조체의 `interface_name` 필드에 설정합니다

```text
[E302] cannot connect hand: permission denied opening CAN socket on '<name>'
```

- 원인: OS가 CAN socket을 열지 못하게 막음. CAN socket을 여는 데에는 root 권한이 필요하지 않으므로, process를 실행하는 환경(container, AppArmor·SELinux 같은 보안 정책)이 막는 경우입니다
- 조치: 실행 환경이 CAN socket을 허용하는지 확인합니다

```text
[E303] cannot connect hand: CAN not supported by the kernel
```

- 원인: 커널의 CAN 모듈(`can`, `can_raw`)을 load하지 못함
- 조치: `sudo modprobe can can_raw`를 실행합니다. 직접 빌드한 커널이면 [3.2.5 커널 빌드 옵션 설정](03_real_time_kernel_setup.md#25-커널-빌드-옵션-설정)의 `CONFIG_CAN`·`CONFIG_CAN_RAW`를 확인합니다

```text
[E304] cannot connect hand: kernel or interface '<name>' is not configured for CAN-FD (CAN_RAW_FD_FRAMES)
```

- 원인: 커널이 CAN socket의 CAN FD 옵션(`CAN_RAW_FD_FRAMES`)을 받아들이지 않음
- 조치: [4.1.4 연결 확인](04_can_fd_setup.md#14-연결-확인)의 명령어로 interface가 CAN FD(`<FD>`)로 설정되어 있는지 확인합니다

```text
[E305] cannot connect hand: CAN interface '<name>' is down
```

- 원인: interface가 DOWN 상태
- 조치: [4.1.3 Interface 활성화](04_can_fd_setup.md#13-interface-활성화)의 절차로 interface를 `up` 상태로 전환합니다

```text
[E306] cannot connect hand: CAN interface '<name>' could not be opened (<reason>)
```

- 원인: E301~E305가 아닌 이유로 interface를 열지 못함. `<reason>`은 OS가 반환한 오류 설명입니다
- 조치: [CAN FD 설정](04_can_fd_setup.md#1-interface-설정)의 절차로 interface를 다시 `up` 상태로 전환합니다

```text
[E307] cannot connect hand: another master is commanding this hand on <name>
[E307] cannot run hand: another master is commanding this hand on <name>
[E307] cannot home hand: another master is commanding this hand on <name>
```

- 원인: 다른 프로그램이 이 로봇 핸드에 명령을 송신하고 있음. 같은 컴퓨터의 프로그램일 수도 있고, 같은 CAN bus에 연결된 다른 컴퓨터일 수도 있습니다. `run()`·`home()` 함수는 직전 150 ms 안에 다른 프로그램의 명령이 들어왔으면 거부합니다
- 상태: `lifecycle` 값은 호출 전 상태로 남습니다
- 조치: 다른 프로그램을 끝내고 실패한 함수를 다시 호출합니다

```text
[E307] hand faulted (another master commanding this hand)
```

- 원인: SDK가 이 로봇 핸드에 명령을 송신하는 동안(`Running` 상태, 호밍, stop, fault 해제 중) 다른 프로그램의 명령이 들어옴. 이 줄은 SDK가 그 순간에 log에 남기는 critical 줄입니다
- 상태: `Faulted`가 되고 `error_code` 필드 값은 `307`입니다. 그때 결과를 기다리던 `home()`·`stop()`·`disconnect()`·`clear_fault()` 함수는 `cannot home hand: hand faulted (another master commanding this hand)`처럼 자기 동작 이름으로 시작하는 메시지를 던집니다. `disconnect()` 함수는 연결을 끊고 `lifecycle` 값을 `Disconnected`로 둔 뒤 던집니다
- 조치: 다른 프로그램을 끝내고 `clear_fault()` 함수를 호출합니다

## 5. E4xx 통신

E4xx는 PC와 로봇 핸드 사이의 통신이 끊겼다는 뜻입니다. 먼저 다음을 확인하십시오.

1. 로봇 핸드 전원이 켜져 있는지
2. CAN 케이블이 연결되어 있는지
3. [4.1.4 연결 확인](04_can_fd_setup.md#14-연결-확인)의 명령어로 interface가 CAN FD(`<FD>`)로 설정되어 있는지. 아니면 [4.1.3 Interface 활성화](04_can_fd_setup.md#13-interface-활성화)대로 다시 `up` 상태로 전환
4. `interface_name`·`hand_side` 필드가 실제로 연결된 로봇 핸드와 맞는지. SDK는 `hand_side` 필드로 정한 쪽의 데이터만 받습니다

통신을 복구한 뒤 error code별로 적힌 호출을 다시 하십시오.

> [!WARNING]
> 통신이 끊긴 동안에는 SDK가 stop을 송신할 수 없으므로, 로봇 핸드 전원이 켜져 있으면 액추에이터가
> 마지막으로 받은 명령을 그대로 유지합니다.

---

```text
[E401] cannot connect hand: no data received from <name> within 10 s
[E401] cannot connect hand: no <frames> frames from <name> within 10 s
```

- 원인: `connect()` 함수가 10초 안에 필요한 데이터를 받지 못함. 첫 줄은 이 로봇 핸드의 데이터를 하나도 받지 못한 경우, 둘째 줄은 일부만 받은 경우이고 `<frames>`는 오지 않은 데이터의 종류 이름과 CAN ID입니다. 필요한 데이터는 [`ConnectionMode`](07_cpp_api_reference/types_config.md#connectionmode-열거형) 열거형과 `tactile_safety_policy` 필드로 정해집니다
- `connect()` 함수가 실패한 경우: `lifecycle` 값은 `Disconnected`로 남습니다. 원인을 해결한 뒤 `connect()` 함수를 다시 호출합니다
- `clear_fault()` 함수가 실패한 경우: 메시지는 `cannot clear fault`로 시작하고, `lifecycle` 값은 이 error code를 원인으로 한 `Faulted`로 남습니다. `clear_fault()` 함수를 다시 호출합니다
- 촉각 센서가 없거나 끈 로봇 핸드: `connection_mode`를 `TactileExcluded`로 두거나 `tactile_safety_policy`를 `LooseSafe`로 둡니다

```text
[E402] cannot stop hand: stop not confirmed (CAN communication failed)
[E402] hand faulted (stop not confirmed)
```

- 원인: SDK가 stop을 보냈지만 통신이 실패해 1000 ms 안에 확인하지 못함. 둘째 줄은 SDK가 같은 순간에 log에 남기는 critical 줄입니다
- 상태: `Faulted`가 되고 `error_code` 필드 값은 `402`입니다. 확인하지 못한 액추에이터의 `issue`는 `StopUnconfirmed`입니다
- `stop()` 함수가 실패한 경우: 위 메시지를 던집니다. 통신을 복구한 뒤 `clear_fault()` 함수를 호출하고, 바로 복구할 수 없으면 로봇 핸드 전원을 내립니다
- `disconnect()` 함수가 stop을 확인하지 못한 경우: 연결은 끊기고 `lifecycle` 값은 `Disconnected`가 됩니다. 던지는 메시지는 `disconnected without stop confirmation: stop not confirmed (CAN communication failed)`입니다
- `run()`·`home()` 함수가 실패해 SDK가 송신한 stop을 확인하지 못한 경우: 원래 실패 메시지 뒤에 `, then stop not confirmed (CAN communication failed)`가 붙고 error code는 E402입니다

```text
[E403] communication lost (no <frames>)
```

- 원인: 제어·통신 루프가 액추에이터 데이터 한 종류를 100 ms 동안 받지 못해 `lifecycle` 값을 `Faulted`로 바꿈. `Connected`와 `Running` 모두에서 일어납니다. `<frames>`는 수신이 끊긴 데이터의 종류 이름과 CAN ID입니다. tactile safety policy가 `StrictSafe`이면 `Running`에서 촉각 데이터 수신이 끊겨도 SDK가 같은 줄을 남깁니다
- 상태: `Faulted`이고 `error_code` 필드 값은 `403`입니다
- 조치: 통신을 복구한 뒤 `clear_fault()` 함수를 호출합니다

log 줄의 `no <frames>` 뒤에 `, last RX error: conflicting command`가 붙으면, 연결한 뒤 다른 프로그램이 같은
로봇 핸드에 명령을 송신한 적이 있다는 뜻입니다. 그 프로그램을 끝낸 뒤 `clear_fault()` 함수를 호출하십시오.

```text
[E403] cannot <action>: tactile frames lost (<frames>)
```

- 원인: `TactileIncluded`에서 tactile safety policy가 `Safe`나 `StrictSafe`일 때 `run()` 함수나 `home()` 함수를 호출했는데 촉각 데이터 수신이 끊겨 있음
- 상태: 호출은 상태를 변경하지 않고 lifecycle은 `Connected`로 남습니다
- 조치: 촉각 센서 연결을 확인한 뒤 다시 호출합니다. 촉각 데이터 없이 운전하려면 `tactile_safety_policy`를 `LooseSafe`로 둡니다

```text
[E404] CAN TX failed (errno <number>: <text>)
```

- 원인: 송신이 실패해 제어·통신 루프가 `lifecycle` 값을 `Faulted`로 바꿈. `(errno …)`는 OS가 반환한 오류이고 없을 수도 있습니다
- 상태: `Faulted`이고 `error_code` 필드 값은 `404`입니다. SDK는 이 뒤로 로봇 핸드에 아무것도 송신하지 않습니다
- 조치: 통신을 복구한 뒤 `clear_fault()` 함수를 호출합니다

## 6. E5xx 액추에이터

E5xx는 통신은 정상이지만 액추에이터가 응답하지 않거나, 오류를 보고하거나, 요청을 끝내지 못했을 때 나옵니다.
[`get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics) 함수의 `actuator_health` 필드에서
액추에이터마다의 `issue`와 `actuator_error_code`를 확인하고([13.9 액추에이터 error code와 issue](#9-액추에이터-error-code와-issue)),
error code별로 적힌 호출을 다시 하십시오.

---

```text
[E501] cannot <action>: actuators not responding (<list>)
```

- 원인: `run()`·`home()`·`clear_fault()` 함수를 호출했는데, 연결 뒤 1초가 지나도 데이터를 한 번도 송신하지 않은 액추에이터가 있음. `<list>`는 그 액추에이터 인덱스이고, 그 액추에이터의 `issue`는 `NoResponse`입니다
- 상태: 호출은 상태를 변경하지 않습니다. `clear_fault()` 함수가 `Faulted`에서 실패하면 이 error code를 원인으로 한 `Faulted`로 남습니다
- 조치: 로봇 핸드 전원을 켠 직후라면 잠시 뒤 다시 호출합니다. 고장 난 액추에이터를 빼고 사용하려면 그 액추에이터 인덱스를 [`HandConfig`](07_cpp_api_reference/types_config.md#handconfig-구조체) 구조체의 `disabled_actuators` 필드에 넣고 hand를 다시 만듭니다

```text
[E502] cannot <action>: actuator errors (<list>)
```

- 원인: `run()` 함수나 `home()` 함수를 호출했는데, `actuator_safety_policy` 필드가 허용하지 않는 오류를 보고한 액추에이터가 있음([`SafetyPolicy`](07_cpp_api_reference/types_config.md#safetypolicy-열거형)). `<list>`는 액추에이터 인덱스와 오류 이름입니다
- 상태: 호출은 상태를 변경하지 않고 lifecycle은 `Connected`로 남습니다
- 조치: `clear_fault()` 함수로 오류를 해제한 뒤 다시 호출합니다. 오류 이름이 `UnderVoltageError`이면 먼저 로봇 핸드 전원을 점검합니다. `clear_fault()` 함수가 E506으로 실패하거나 같은 오류가 반복되면 문의해 주십시오

```text
[E503] cannot run hand: actuators did not reach operation enabled within 4000 ms
```

- 원인: 오류가 없는 액추에이터가 4000 ms 안에 모두 enable되지 않음. enable되지 않은 액추에이터의 `issue`는 `EnableTimeout`입니다
- 상태: SDK가 stop을 확인한 뒤 `Connected`가 됩니다
- 조치: [`run()`](07_cpp_api_reference/hand.md#handrun) 함수를 다시 호출합니다

```text
[E504] homing failed at (<k>/6) <step>: <reason> (actuators <list>)
[E504] cannot home hand: homing failed at (<k>/6) <step> (actuators <list>)
```

- 원인: 호밍이 한 단계를 끝내지 못함. 첫 줄은 warn level log 줄, 둘째 줄은 예외입니다. `<list>`는 실패한 액추에이터 인덱스이고, 그 액추에이터의 `issue`에 실패한 단계가 남습니다(아래 표)
- 상태: `homing_state` 값이 `Failed`가 되고, SDK가 stop을 확인한 뒤 `Connected`가 됩니다. `auto_home` 값이 `true`이면 `run()` 함수도 이 메시지를 던집니다
- 조치: 원인을 해결한 뒤 [`home()`](07_cpp_api_reference/hand.md#handhome) 함수를 다시 호출합니다. 응답하지 않는 액추에이터는 `disabled_actuators` 필드에 넣고 hand를 다시 만듭니다

| `<step>` | `<reason>` | `issue` |
|---|---|---|
| `(1/6) Enable` | `actuators did not reach operation enabled` | `HomingEnableTimeout` |
| `(2/6) Disable` | `actuators did not leave operation enabled` | `HomingDisableTimeout` |
| `(3/6) ReEnable` | `actuators did not re-enable with the homing flag cleared` | `HomingReEnableTimeout` |
| `(6/6) SetHome` | `actuators reported a homing error` | `HomingSetHomeError` |
| `(6/6) SetHome` | `actuators did not finish setting home` | `HomingSetHomeTimeout` |

```text
[E505] cannot stop hand: actuators did not stop within 1000 ms
[E505] hand faulted (stop timed out)
```

- 원인: 통신은 정상이지만 액추에이터가 1000 ms 안에 stop 상태가 되지 않음. 둘째 줄은 SDK가 같은 순간에 log에 남기는 critical 줄입니다
- 상태: `Faulted`가 되고 `error_code` 필드 값은 `505`입니다. 확인하지 못한 액추에이터의 `issue`는 `StopUnconfirmed`입니다
- `stop()` 함수가 실패한 경우: 위 메시지를 던집니다. `clear_fault()` 함수를 호출하거나 로봇 핸드 전원을 내립니다
- `disconnect()` 함수가 stop을 확인하지 못한 경우: 연결은 끊기고 `lifecycle` 값은 `Disconnected`가 됩니다. 던지는 메시지는 `disconnected without stop confirmation: actuators did not stop within 1000 ms`입니다
- `run()`·`home()` 함수가 실패해 SDK가 stop을 보냈지만 액추에이터가 1000 ms 안에 stop 상태가 되지 않은 경우: 원래 실패 메시지 뒤에 `, then actuators did not stop within 1000 ms`가 붙고 error code는 E505입니다

> [!WARNING]
> stop을 확인하지 못한 채 끝나면 로봇 핸드가 마지막 명령을 그대로 유지할 수 있습니다.

```text
[E506] actuator errors not cleared in time, <n> actuator(s):
actuator <index> <error> for <ms> ms
```

- 원인: `Running` 상태에서 액추에이터가 오류를 보고하거나 오류 없이 enable이 해제된 뒤, 제한 시간 안에 오류가 해제되고 다시 enable되지 않음. 제한 시간은 100 ms이고, actuator safety policy가 `Safe`일 때의 `UnderVoltageError`만 1000 ms입니다. critical 줄 아래에 오류가 해제되지 않은 액추에이터가 한 줄씩 붙습니다
- 상태: `Faulted`이고 `error_code` 필드 값은 `506`입니다. 그 액추에이터의 `issue`는 `ErrorClearFailed`입니다
- 조치: `clear_fault()` 함수를 호출합니다. 오류 이름이 `UnderVoltageError`이면 먼저 로봇 핸드 전원을 점검합니다. `clear_fault()` 함수가 E506으로 실패하거나 같은 오류가 반복되면 문의해 주십시오

```text
[E506] cannot clear fault: actuator errors not cleared (<list>)
```

- 원인: `clear_fault()` 함수가 1초 안에 액추에이터 오류를 해제하지 못함. actuator safety policy가 허용하는 오류만 남았으면 warn 줄을 남기고 성공합니다
- 상태: `Connected`에서 호출했으면 `Connected`로, `Faulted`에서 호출했으면 이 error code를 원인으로 한 `Faulted`로 남습니다. 남은 액추에이터의 `issue`는 `ErrorClearFailed`입니다
- 조치: `clear_fault()` 함수를 다시 호출합니다. 오류 이름이 `UnderVoltageError`이면 먼저 로봇 핸드 전원을 점검합니다. 다시 호출해도 같은 메시지가 나오면 문의해 주십시오

```text
[E507] actuator error limit reached (3 of 3), <n> actuator(s) in error:
actuator <index> <error>
```

- 원인: `Running` 상태에서 센 액추에이터 오류가 이번 운전에서 3번째가 됨. 새로 보고된 오류와, 오류 없이 enable이 해제된 것(`EnableLost`)을 각각 1번으로 셉니다. `actuator_safety_policy` 필드가 `Safe`이면 `UnderVoltageError`는 세지 않습니다
- 상태: `Faulted`이고 `error_code` 필드 값은 `507`입니다. 3번째 오류가 생긴 순간 오류 상태인 액추에이터의 `issue`는 `ErrorLimitReached`입니다
- 조치: `clear_fault()` 함수를 호출합니다. 오류 이름이 `UnderVoltageError`이면 먼저 로봇 핸드 전원을 점검합니다. `clear_fault()` 함수가 E506으로 실패하거나 같은 오류가 반복되면 문의해 주십시오. 횟수는 `run()` 함수나 `home()` 함수로 운전을 시작할 때마다 0부터 셉니다

## 7. E6xx 제어·통신 루프

```text
[E601] cannot connect hand: failed to start SDK threads (<reason>)
```

- 원인: SDK의 스레드를 만들지 못함. `<reason>`은 OS가 반환한 오류입니다
- `connect()` 함수가 실패한 경우: `lifecycle` 값은 `Disconnected`로 남습니다
- `clear_fault()` 함수가 실패한 경우: 메시지는 `cannot clear fault`로 시작하고, `lifecycle` 값은 이 error code를 원인으로 한 `Faulted`로 남습니다
- 조치: process의 스레드·메모리 한도를 확인한 뒤 실패한 함수를 다시 호출합니다

```text
[E602] control loop terminated, stop sent without confirmation (<reason>)
```

- 원인: 제어·통신 루프가 예외로 끝남. SDK 내부 오류입니다
- 상태: `Faulted`이고 `error_code` 필드 값은 `602`입니다. SDK는 stop을 송신하지만 확인하지는 못합니다
- 조치: `clear_fault()` 함수를 호출합니다

## 8. E9xx 예상하지 못한 오류

```text
[E901] cannot <action>: unexpected failure (<detail>)
```

- 원인: 분류되지 않은 예외. SDK 내부 오류입니다. `<action>`은 실패한 호출이고, `<detail>`은 예외의 내용입니다. 내용을 알 수 없으면 `unknown exception`으로 적힙니다
- 상태: `set_*()` 함수와 `reset_tactile_bias()` 함수는 `false`를 반환하고 이 메시지를 warn level log로 남깁니다

```text
[E902] cannot <action>: <reason>
```

- 원인: SDK 내부 상태가 예상과 다름. SDK 내부 오류입니다. 원인이 기록되지 않은 `Faulted` 상태에서는 `<reason>`이 괄호 없는 `hand faulted`입니다

## 9. 액추에이터 error code와 issue

[`get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics) 함수의 `actuator_health` 필드는
액추에이터마다 `issue`·`actuator_error_code` 필드를 갖습니다. 배열 전체를 훑는 예제는 [6.8.5.1 상태 값](06_cpp_usage_guide.md#851-상태-값)에
있습니다.

### 9.1 액추에이터 error code

`actuator_error_code` 필드의 값은 [`ActuatorErrorCode`](07_cpp_api_reference/types_diagnostics.md#actuatorerrorcode-열거형)
열거형이고, `None`이면 그 액추에이터에 오류가 없습니다. 오류가 생기면 SDK가 `actuator <index> <name> (0x<code>)`
warn 줄을 남깁니다. 오류는 `clear_fault()` 함수로 해제합니다. 값이 `UnderVoltageError`이면 먼저 로봇 핸드 전원을
점검합니다. 해제되지 않거나 같은 오류가 반복되면 [1.2 Error code 범위](#12-error-code-범위)에 적은 방법으로 문의해
주십시오.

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
| 표에 없는 값 | 액추에이터가 송신한 code 그대로. `to_string()`은 `"Unknown"`을 반환하고, log 줄에는 `Unknown (0x<code>)`로 기록 |

### 9.2 액추에이터 issue

`issue` 필드는 SDK가 액추에이터별로 감지해 기록한 문제이고, 값은
[`ActuatorIssue`](07_cpp_api_reference/types_diagnostics.md#actuatorissue-열거형) 열거형입니다.

| 값 | 기록되는 때 | error code |
|---|---|---|
| `NoResponse` | 연결 뒤 1 s가 지나도 데이터를 한 번도 송신하지 않은 경우 | [E501](#6-e5xx-액추에이터) |
| `EnableTimeout` | `run()`이 4 s 안에 enable시키지 못한 경우 | [E503](#6-e5xx-액추에이터) |
| `ErrorLimitReached` | 운전 중 오류 횟수가 한도에 닿은 순간 오류 상태였던 경우 | [E507](#6-e5xx-액추에이터) |
| `StopUnconfirmed` | stop 확인이 수신되지 않은 경우 | [E402](#5-e4xx-통신)·[E505](#6-e5xx-액추에이터) |
| `HomingEnableTimeout` · `HomingDisableTimeout` · `HomingReEnableTimeout` | 호밍 1~3단계가 제한 시간 안에 끝나지 않은 경우 | [E504](#6-e5xx-액추에이터) |
| `HomingSetHomeError` · `HomingSetHomeTimeout` | 호밍 6단계에서 오류를 보고했거나 제한 시간 안에 끝나지 않은 경우 | [E504](#6-e5xx-액추에이터) |
| `ErrorClearFailed` | 운전 중 제한 시간 안에, 또는 `clear_fault()`가 오류를 해제하지 못한 경우 | [E506](#6-e5xx-액추에이터) |
