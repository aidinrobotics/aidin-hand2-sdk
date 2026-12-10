[← AIDIN Hand Gen2 SDK](../../README.ko.md) | [English](../en/13_error_messages.md) | 한국어

# 오류 메시지와 조치

이 문서는 SDK가 예외와 log에 붙이는 error code(`E401` 등)별로 원인과 조치를 설명합니다. 호출 순서는
[6. C++ 사용 가이드](06_cpp_usage_guide.md), 심볼과 필드는 [7. C++ API 레퍼런스](07_cpp_api_reference.md)에 있습니다.
log를 출력하는 sink의 설정은 [8. C++ 로깅](08_cpp_logging.md)에 있습니다.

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

[`Exception`](07_cpp_api_reference/types_error.md#exception-클래스) 클래스의 `what()` 함수가 반환하는 문자열과
SDK가 남기는 오류 log는 다음 형식입니다.

```text
[<side>] [E<code>] cannot <action>: <reason> (<detail>)    예외의 what(), 거부된 set_*() 호출의 log 줄
[<side>] [E<code>] <event> (<detail>)                      SDK가 log에만 남기는 사건
```

- 이 문서의 error code별 메시지는 `[<side>]`를 생략하고 error code부터 씁니다.
- `set_*()`·`reset_tactile_bias()` 함수가 요청을 거부하면 `false`를 반환하고, SDK가 같은 메시지를 log에 남깁니다([8.5 Log 기록](08_cpp_logging.md#5-log-기록)).
- error code마다 원인·상태·조치를 쓰고, 함수마다 다르면 "`stop()` 함수가 실패한 경우"처럼 나눠 씁니다.
- [`destroy()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy) 함수는 stop을 확인하지 못하면 예외를 던지지 않고, SDK가 같은 메시지를 log에 남깁니다.

`Faulted` 상태로 전환한 사건과 애플리케이션 코드 밖에 원인이 있는 실패에 대해 SDK는 사건이 발생한 순간의
Diagnostics 표를 log에 함께 남깁니다. Diagnostics 표의 각 행은 [8.5 Log 기록](08_cpp_logging.md#5-log-기록)에 있습니다.

### 1.2 Error code 범위

error code의 백의 자리는 원인을 확인할 곳을 나타냅니다.

| error code | 확인할 곳 |
|---|---|
| E1xx | 함수에 전달한 인자나 `HandConfig` 구조체의 필드 값 |
| E2xx | 호출 순서<br>현재 lifecycle에서 허용되지 않는 호출 |
| E3xx | PC의 CAN 설정<br>CAN interface 열기 실패 |
| E4xx | 통신<br>로봇 핸드 데이터의 수신 중단이나 송신 실패 |
| E5xx | 액추에이터<br>무응답, 오류 보고, 요청한 상태에 도달하지 못한 경우 |
| E6xx | SDK의 제어·통신 루프 |
| E9xx | 예상하지 못한 오류<br>SDK 내부 오류 |

E3xx·E401·E403·E404는 케이블, 전원, CAN interface 같은 통신 경로의 실패이고, 원인을 해결한 뒤 다시 시도해 복구할 수
있으므로 [`can_reconnect()`](07_cpp_api_reference/types_error.md#can_reconnect-함수) 함수가 `true`를 반환합니다.

error code별 조치로 해결되지 않거나 같은 오류가 반복되면 문의하십시오. 원인에 SDK 내부 오류라고 적힌 error code는
바로 문의하십시오.

### 1.3 Faulted에서 거부된 호출

`lifecycle` 필드 값이 `Faulted`이면 상태 전이 함수 중 [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault)·
[`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect) 함수만 호출할 수 있습니다. 다른 상태 전이 함수와
[`set_command()`](07_cpp_api_reference/hand.md#handset_command)·
[`set_tactile_bias()`](07_cpp_api_reference/hand.md#handset_tactile_bias)·
[`reset_tactile_bias()`](07_cpp_api_reference/hand.md#handreset_tactile_bias) 함수는 로봇 핸드를 `Faulted` 상태로 전환한
사건의 error code로 실패합니다. 상태 전이 함수는 예외를 던지고, `set_command()`·`set_tactile_bias()`·`reset_tactile_bias()`
함수는 요청을 거부하고 `false`를 반환하며, SDK가 같은 메시지를 log에 남깁니다. 메시지는 다음 형식입니다.

```text
[E<code>] cannot <action>: hand faulted (<event>)
```

- 원인: `E<code>`와 `<event>`는 로봇 핸드를 `Faulted` 상태로 전환한 사건입니다. 같은 error code가 [`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics-구조체) 구조체의 `error_code` 필드에 있습니다
- 상태: `Faulted` 상태가 유지됩니다
- 조치: `E<code>` error code의 조치를 따른 뒤 `clear_fault()` 함수를 호출합니다

| `<event>` | error code |
|---|---|
| `another master commanding this hand` | [E307](#4-e3xx-can-설정) |
| `stop not confirmed` | [E402](#5-e4xx-통신) |
| `communication lost` | [E403](#5-e4xx-통신) |
| `CAN TX failed` | [E404](#5-e4xx-통신) |
| `stop timed out` | [E505](#6-e5xx-액추에이터) |
| `actuator errors not cleared` | [E506](#6-e5xx-액추에이터) |
| `actuator error limit reached` | [E507](#6-e5xx-액추에이터) |
| `control loop terminated` | [E602](#7-e6xx-제어통신-루프) |
| `fault clear failed` | 실패한 `clear_fault()` 함수의 error code(E3xx·E401·E501 등) |

원인이 기록되지 않은 `Faulted` 상태에서는 호출이 E902와 괄호 없는 `hand faulted`로 실패합니다. E902는 SDK 내부 오류입니다.

## 2. E1xx 인자와 설정

E1xx로 실패한 호출은 상태를 변경하지 않습니다. 인자 값이나 필드 값을 고쳐 다시 호출하십시오.

- `cannot create HandConfig`로 시작하는 E101~E103은 [`HandConfig`](07_cpp_api_reference/types_config.md#handconfig-구조체) 구조체의 생성자가 던지며, SDK는 log를 남기지 않습니다.
- `cannot set`으로 시작하는 E105~E109, E112, E113은 `set_*()` 함수가 요청을 거부할 때 SDK가 남기는 warning log입니다.
  `set_*()` 함수는 요청을 거부하고 `false`를 반환합니다([6.5.2.2 값에 따른 거부](06_cpp_usage_guide.md#522-값에-따른-거부)).

---

```text
[E101] cannot create HandConfig: interface_name must not be empty
```

- 원인: `HandConfig` 구조체 생성자의 첫 인자가 빈 문자열인 경우

```text
[E102] cannot create HandConfig: hand_side must be HandSide::Left or HandSide::Right
```

- 원인: `hand_side` 필드 값이 `HandSide` 열거형 범위 밖인 경우

```text
[E103] cannot create HandConfig: hand_model must be HandModel::Gen2 or HandModel::Gen2B
[E103] cannot create hand: hand_model must be HandModel::Gen2 or HandModel::Gen2B
[E103] cannot get description: hand_model must be HandModel::Gen2 or HandModel::Gen2B
[E103] cannot compute kinematics: hand_model must be HandModel::Gen2 or HandModel::Gen2B
```

- 원인: `HandConfig` 구조체의 생성자, [`create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate) 함수, [`get_description()`](07_cpp_api_reference/types_description.md#get_description-함수) 함수, [kinematics 함수](07_cpp_api_reference/hand_kinematics.md)에 전달한 `hand_model` 값이 `HandModel` 열거형 범위 밖인 경우
- 조치: 문자열을 `HandModel` 값으로 변환할 때는 [`parse_hand_model()`](07_cpp_api_reference/types_description.md#parse_hand_model-함수) 함수를 사용합니다

```text
[E104] cannot <action>: connection mode is tactile only
```

- 원인: `connection_mode` 필드 값이 `ConnectionMode::TactileOnly`인 `Hand` 객체에서 [`run()`](07_cpp_api_reference/hand.md#handrun)·[`home()`](07_cpp_api_reference/hand.md#handhome) 함수를 호출한 경우
- 조치: 액추에이터를 제어하려면 `connection_mode` 필드를 [`ConnectionMode`](07_cpp_api_reference/types_config.md#connectionmode-열거형) 열거형의 `TactileIncluded`나 `TactileExcluded`로 설정한 `HandConfig` 구조체로 `Hand` 객체를 다시 생성합니다

```text
[E105] cannot set max effort: limit contains NaN/Inf
```

- 원인: [`set_max_effort()`](07_cpp_api_reference/hand.md#handset_max_effort) 함수에 전달한 값에 NaN이나 Inf가 있는 경우. SDK는 0~2000 밖의 값을 `0` 또는 `2000`으로 제한해 적용합니다

```text
[E106] cannot set controller config: joint position cutoff_freq and deadband must be finite and >= 0
```

- 원인: [`JointPositionConfig`](07_cpp_api_reference/types_config.md#jointpositionconfig-구조체) 구조체의 `cutoff_freq`·`deadband` 필드 값 중 하나가 NaN 또는 Inf이거나 음수인 경우

```text
[E107] cannot set controller config: joint impedance stiffness must be finite and in [0, 1]
```

- 원인: [`JointImpedanceConfig`](07_cpp_api_reference/types_config.md#jointimpedanceconfig-구조체) 구조체의 `stiffness` 필드에 NaN 또는 Inf, 0~1 밖의 값이 있는 경우

```text
[E108] cannot set controller config: joint impedance cutoff_freq must be finite and >= 0
```

- 원인: `JointImpedanceConfig` 구조체의 `cutoff_freq` 필드 값이 NaN 또는 Inf이거나 음수인 경우

```text
[E109] cannot set command: target has <n> values, expected <count>
[E109] cannot clamp command: target has <n> values, expected <count>
[E109] cannot set max effort: limit has <n> values, expected <count>
[E109] cannot set controller config: stiffness has <n> values, expected <count>
[E109] cannot compute kinematics: <input> has <n> values, expected <count>
```

- 원인: 전달한 배열의 길이가 `<count>`와 다른 경우. 빈 vector도 E109입니다. `<count>`는 다음 표의 [`HandDescription`](07_cpp_api_reference/types_description.md#handdescription-구조체) 구조체 필드 값입니다
- 상태: [`set_command()`](07_cpp_api_reference/hand.md#handset_command) 함수와 설정 함수는 요청을 거부하고 `false`를 반환합니다. `set_command()` 함수가 E109로 명령을 거부하면 `rejected_command_count` 필드 값은 증가하지 않습니다. `clamp()` 함수와 kinematics 함수는 E109 예외를 던지고 출력 인자에 값을 쓰지 않습니다
- 조치: 배열의 길이를 [`Hand::get_description()`](07_cpp_api_reference/hand.md#handget_description) 함수가 반환하는 `HandDescription` 구조체의 필드 값에 맞춥니다. 명령 객체를 `JointPositionCommand command(hand.get_description());`처럼 생성하면 `target` 필드의 길이가 맞습니다

| 메시지 | 배열 | `<count>` |
|---|---|---|
| `cannot set command` | 관절 명령의 `target` | `active_joint_count` |
| `cannot set command` | 액추에이터 명령의 `target` | `actuator_count` |
| `cannot clamp command` | `clamp(description)`을 호출한 관절 명령의 `target` | `active_joint_count` |
| `cannot set max effort` | `set_max_effort()` 함수에 전달한 `limit` | `actuator_count` |
| `cannot set controller config` | `JointImpedanceConfig` 구조체의 `stiffness` | `active_joint_count` |
| `cannot compute kinematics: encoder` | [`fk_actuator_to_joint()`](07_cpp_api_reference/hand_kinematics.md#fk_actuator_to_joint-함수) 함수에 전달한 `encoder` | `actuator_count` |
| `cannot compute kinematics: active_joint` | [`ik_joint_to_actuator()`](07_cpp_api_reference/hand_kinematics.md#ik_joint_to_actuator-함수) 함수에 전달한 `active_joint` | `active_joint_count` |

```text
[E110] cannot read tactile: <area> has <size> taxels, asked for <index>
```

- 원인: [`TactileState`](07_cpp_api_reference/types_state.md#tactilestate-클래스) 객체에서 읽은 촉각 영역의 taxel 수 이상인 인덱스로 값을 읽은 경우. 로봇 핸드에 없는 촉각 영역의 taxel 수는 0입니다
- 조치: 인덱스를 촉각 영역의 `size()` 함수가 반환하는 값보다 작게 지정합니다

```text
[E111] cannot <action>: hand_model is <configured>, the hand reports <reported>
```

- 원인: 로봇 핸드가 보고한 모델이 `HandConfig` 구조체의 `hand_model` 필드 값과 다른 경우
- 상태: [`connect()`](07_cpp_api_reference/hand.md#handconnect) 함수가 실패하면 SDK가 연결을 끊고 lifecycle은 `Disconnected`입니다. `Faulted` 상태에서 호출한 [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) 함수가 실패하면 E111을 원인으로 `Faulted` 상태가 유지됩니다
- 조치: `hand_model` 필드를 로봇 핸드의 모델로 설정한 `HandConfig` 구조체로 `Hand` 객체를 다시 생성합니다

```text
[E112] cannot set command: target contains NaN/Inf or a value out of range
```

- 원인: `set_command()` 함수에 전달한 명령의 `target` 필드에 NaN이나 Inf가 있거나, [`ActuatorPositionCommand`](07_cpp_api_reference/types_command.md#actuatorpositioncommand-구조체) 구조체의 `target` 필드에 `int32` 범위 밖의 값이 있는 경우
- 상태: `set_command()` 함수는 명령을 거부하고 `false`를 반환하며, SDK는 직전 명령을 계속 송신합니다. [`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics-구조체) 구조체의 `rejected_command_count` 필드가 1 증가합니다
- 조치: `target` 필드를 [검사](07_cpp_api_reference/types_command.md#검사)의 조건에 맞춥니다

```text
[E113] cannot set workspace clamp: mode is not a WorkspaceClamp value
```

- 원인: [`set_workspace_clamp()`](07_cpp_api_reference/hand.md#handset_workspace_clamp) 함수에 [`WorkspaceClamp`](07_cpp_api_reference/types_config.md#workspaceclamp-열거형) 열거형에 정의되지 않은 값을 전달한 경우
- 상태: `set_workspace_clamp()` 함수는 요청을 거부하고 `false`를 반환합니다
- 조치: `WorkspaceClamp::Nearest`나 `WorkspaceClamp::PreserveFlexion`을 전달합니다

## 3. E2xx 호출 순서

E2xx는 현재 lifecycle에서 호출할 수 없는 함수를 호출한 경우입니다. E2xx로 실패한 호출은 상태를 변경하지 않습니다.
현재 lifecycle은 [`get_lifecycle()`](07_cpp_api_reference/hand.md#handget_lifecycle) 함수로 확인하고, lifecycle별로
호출할 수 있는 함수는 [6.2.2 상태 전이 호출](06_cpp_usage_guide.md#22-상태-전이-호출)의 표에 있습니다.

---

```text
[E201] cannot connect hand: already connected
```

- 원인: `Running` 상태에서 [`connect()`](07_cpp_api_reference/hand.md#handconnect) 함수를 호출한 경우. `connect()` 함수는 `Connected` 상태에서는 상태 전이 없이 즉시 반환합니다
- 조치: 다시 연결하려면 [`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect) 함수를 호출한 뒤 `connect()` 함수를 호출합니다

```text
[E202] cannot <action>: not connected
```

- 원인: `Disconnected` 상태에서 [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault)·[`run()`](07_cpp_api_reference/hand.md#handrun)·[`stop()`](07_cpp_api_reference/hand.md#handstop)·[`home()`](07_cpp_api_reference/hand.md#handhome)·[`set_command()`](07_cpp_api_reference/hand.md#handset_command)·[`set_tactile_bias()`](07_cpp_api_reference/hand.md#handset_tactile_bias)·[`reset_tactile_bias()`](07_cpp_api_reference/hand.md#handreset_tactile_bias) 함수를 호출한 경우
- 조치: `connect()` 함수를 먼저 호출합니다

```text
[E204] cannot set command: not running
```

- 원인: `Connected` 상태에서, 또는 `run()` 함수가 enable을 확인하기 전에 `set_command()` 함수를 호출한 경우
- 상태: `set_command()` 함수는 명령을 거부하고 `false`를 반환합니다
- 조치: `run()` 함수가 성공한 뒤에 명령을 다시 전달합니다

```text
[E205] cannot set command: not homed
```

- 원인: `homing_state` 필드 값이 `Succeeded`가 되기 전에 `set_command()` 함수를 호출한 경우
- 상태: `set_command()` 함수는 명령을 거부하고 `false`를 반환합니다
- 조치: `home()` 함수가 성공한 뒤에 명령을 다시 전달합니다

```text
[E206] cannot clear fault: running
```

- 원인: `Running` 상태에서 `clear_fault()` 함수를 호출한 경우
- 조치: `stop()` 함수로 `Connected` 상태로 전환한 뒤 `clear_fault()` 함수를 호출합니다

```text
[E207] cannot use hand: hand is destroyed
```

- 원인: 파기된 `HandCore` 객체를 가리키는 `Hand` 객체의 함수를 호출한 경우. [`destroy()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy)·[`destroy_all()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy_all) 함수 호출이 이미 끝났거나 다른 스레드에서 진행 중인 경우와 `HandManager` 객체가 `Hand` 객체보다 먼저 소멸한 경우입니다
- 상태: `set_*()`·`reset_tactile_bias()` 함수는 요청을 거부하고 `false`를 반환합니다. 나머지 함수는 E207 예외를 던집니다
- 조치: 파기된 `HandCore` 객체를 가리키는 `Hand` 객체는 사용하지 않습니다. [`create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate) 함수로 `Hand` 객체를 다시 생성하고, `HandManager` 객체를 `Hand` 객체보다 나중에 소멸시킵니다

## 4. E3xx CAN 설정

E3xx는 [`connect()`](07_cpp_api_reference/hand.md#handconnect) 함수나 `Faulted` 상태에서 호출한
[`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) 함수가 CAN interface를 열지 못한 경우입니다. 원인을 해결한 뒤
실패한 함수를 다시 호출하십시오. E307은 [`run()`](07_cpp_api_reference/hand.md#handrun)·[`home()`](07_cpp_api_reference/hand.md#handhome)
함수 호출과 SDK의 명령 송신 중에도 발생합니다.

- `connect()` 함수가 실패한 경우: lifecycle은 `Disconnected`입니다.
- `clear_fault()` 함수가 실패한 경우: 실패의 error code를 원인으로 `Faulted` 상태가 유지되고, 메시지는 `cannot clear fault`로
  시작합니다.

---

```text
[E301] cannot connect hand: CAN interface '<name>' not found
```

- 원인: `<name>` 이름의 네트워크 interface가 없는 경우. interface 이름이 틀렸거나 CAN 어댑터가 연결되어 있지 않으면 발생합니다
- 조치: `ip link` 명령어로 interface 이름을 확인하고, 확인한 이름을 [`HandConfig`](07_cpp_api_reference/types_config.md#handconfig-구조체) 구조체의 `interface_name` 필드에 설정합니다

```text
[E302] cannot connect hand: permission denied opening CAN socket on '<name>'
```

- 원인: OS가 CAN socket 열기를 거부한 경우. CAN socket을 열 때 root 권한은 필요하지 않으므로, process의 실행 환경(container, AppArmor·SELinux 같은 보안 정책)이 거부한 경우입니다
- 조치: 실행 환경이 CAN socket을 허용하는지 확인합니다

```text
[E303] cannot connect hand: CAN not supported by the kernel
```

- 원인: 커널의 CAN 모듈(`can`, `can_raw`)을 load하지 못한 경우
- 조치: `sudo modprobe can can_raw`를 실행합니다. 직접 빌드한 커널이면 [3.2.5 커널 빌드 옵션 설정](03_real_time_kernel_setup.md#25-커널-빌드-옵션-설정)의 `CONFIG_CAN`·`CONFIG_CAN_RAW`를 확인합니다

```text
[E304] cannot connect hand: kernel or interface '<name>' is not configured for CAN-FD (CAN_RAW_FD_FRAMES)
```

- 원인: 커널이 CAN socket의 CAN FD 옵션(`CAN_RAW_FD_FRAMES`) 설정을 거부한 경우
- 조치: [4.1.4 연결 확인](04_can_fd_setup.md#14-연결-확인)의 명령어로 interface가 CAN FD(`<FD>`)로 설정되어 있는지 확인합니다

```text
[E305] cannot connect hand: CAN interface '<name>' is down
```

- 원인: CAN interface가 DOWN 상태인 경우
- 조치: [4.1.3 Interface 활성화](04_can_fd_setup.md#13-interface-활성화)의 절차로 interface를 `up` 상태로 전환합니다

```text
[E306] cannot connect hand: CAN interface '<name>' could not be opened (<reason>)
```

- 원인: E301~E305가 아닌 이유로 CAN interface를 열지 못한 경우. `<reason>`은 OS가 반환한 오류 설명입니다
- 조치: [4.1 Interface 설정](04_can_fd_setup.md#1-interface-설정)의 절차로 interface를 다시 `up` 상태로 전환합니다

```text
[E307] cannot connect hand: another master is commanding this hand on <name>
[E307] cannot run hand: another master is commanding this hand on <name>
[E307] cannot home hand: another master is commanding this hand on <name>
```

- 원인: 다른 프로그램이 같은 로봇 핸드에 명령을 송신하는 경우. 다른 프로그램은 같은 컴퓨터의 프로그램일 수도 있고, 같은 CAN bus에 연결된 다른 컴퓨터의 프로그램일 수도 있습니다. `run()`·`home()` 함수는 호출 전 150 ms 안에 다른 프로그램의 명령을 수신했으면 실패합니다
- 상태: lifecycle은 호출 전 lifecycle입니다
- 조치: 다른 프로그램을 종료하고 실패한 함수를 다시 호출합니다

```text
[E307] hand faulted (another master commanding this hand)
```

- 원인: SDK가 로봇 핸드에 명령을 송신하는 동안(`Running` 상태, 호밍, stop, `clear_fault()` 함수 실행 중) 다른 프로그램의 명령을 수신한 경우. SDK는 `Faulted` 상태로 전환한 순간 `hand faulted (another master commanding this hand)`를 critical log로 남깁니다
- 상태: `Faulted` 상태로 전환하고 `error_code` 필드 값은 `307`입니다. 전환 시점에 결과를 기다리던 `home()`·[`stop()`](07_cpp_api_reference/hand.md#handstop)·`clear_fault()` 함수는 `cannot home hand: hand faulted (another master commanding this hand)`처럼 함수의 동작 이름으로 시작하는 메시지로 예외를 던집니다. [`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect) 함수는 연결을 끊어 `Disconnected` 상태로 전환한 뒤 `disconnected without stop confirmation: hand faulted (another master commanding this hand)` 메시지로 예외를 던집니다
- 조치: 다른 프로그램을 종료하고 `clear_fault()` 함수를 호출합니다

## 5. E4xx 통신

E4xx는 PC와 로봇 핸드 사이의 통신이 끊긴 경우입니다. 먼저 다음을 확인하십시오.

1. 로봇 핸드의 전원이 켜져 있는지
2. CAN 케이블이 연결되어 있는지
3. [4.1.4 연결 확인](04_can_fd_setup.md#14-연결-확인)의 명령어로 interface가 CAN FD(`<FD>`)로 설정되어 있는지. 설정되어 있지 않으면 [4.1.3 Interface 활성화](04_can_fd_setup.md#13-interface-활성화)의 절차로 interface를 다시 `up` 상태로 전환
4. `interface_name`·`hand_side` 필드 값이 실제로 연결된 로봇 핸드와 맞는지. SDK는 `hand_side` 필드에 지정한 쪽의 데이터만 수신합니다

통신을 복구한 뒤 error code별 조치에 적힌 함수를 다시 호출하십시오.

> [!WARNING]
> 통신이 끊긴 동안에는 SDK가 stop을 송신할 수 없으므로, 로봇 핸드의 전원이 켜져 있으면 액추에이터가
> 마지막으로 수신한 명령을 유지합니다.

---

```text
[E401] cannot connect hand: no data received from <name> within 10 s
[E401] cannot connect hand: no <frames> frames from <name> within 10 s
```

- 원인: [`connect()`](07_cpp_api_reference/hand.md#handconnect) 함수가 10 s 안에 필요한 데이터를 수신하지 못한 경우. 첫째 줄은 로봇 핸드의 데이터를 하나도 수신하지 못한 경우, 둘째 줄은 일부만 수신한 경우이며, `<frames>`는 수신하지 못한 데이터의 종류 이름과 CAN ID입니다. 필요한 데이터는 `connection_mode` 필드([`ConnectionMode`](07_cpp_api_reference/types_config.md#connectionmode-열거형) 열거형)와 `tactile_safety_policy` 필드 값에 따라 다릅니다
- `connect()` 함수가 실패한 경우: lifecycle은 `Disconnected`입니다. 원인을 해결한 뒤 `connect()` 함수를 다시 호출합니다
- [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) 함수가 실패한 경우: 메시지는 `cannot clear fault`로 시작하고, E401을 원인으로 `Faulted` 상태가 유지됩니다. `clear_fault()` 함수를 다시 호출합니다
- 촉각 센서가 없거나 촉각 센서를 사용하지 않는 경우: `connection_mode` 필드를 `TactileExcluded`로 설정하거나 `tactile_safety_policy` 필드를 기본값 `LooseSafe`로 설정합니다

```text
[E402] cannot stop hand: stop not confirmed (CAN communication failed)
[E402] hand faulted (stop not confirmed)
```

- 원인: SDK가 stop을 송신했지만 통신이 실패해 1 s 안에 stop을 확인하지 못한 경우. SDK는 `Faulted` 상태로 전환한 순간 둘째 줄을 critical log로 남깁니다
- 상태: `Faulted` 상태로 전환하고 `error_code` 필드 값은 `402`입니다. stop을 확인하지 못한 액추에이터의 `issue` 필드 값은 `StopUnconfirmed`입니다
- [`stop()`](07_cpp_api_reference/hand.md#handstop) 함수가 실패한 경우: 첫째 줄의 메시지로 예외를 던집니다. 통신을 복구한 뒤 `clear_fault()` 함수를 호출하고, 바로 복구할 수 없으면 로봇 핸드의 전원을 차단합니다
- [`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect) 함수가 stop을 확인하지 못한 경우: SDK가 연결을 끊고 lifecycle은 `Disconnected`입니다. `disconnect()` 함수는 `disconnected without stop confirmation: stop not confirmed (CAN communication failed)` 메시지로 예외를 던집니다
- [`run()`](07_cpp_api_reference/hand.md#handrun)·[`home()`](07_cpp_api_reference/hand.md#handhome) 함수가 실패해 SDK가 송신한 stop을 확인하지 못한 경우: 원래 실패 메시지 뒤에 `, then stop not confirmed (CAN communication failed)`가 붙고 error code는 E402입니다

```text
[E403] communication lost (no <frames>)
```

- 원인: 제어·통신 루프가 액추에이터 데이터 중 한 종류를 수신하지 못해(`position`·`velocity`·`current`: 100 ms, `status`: 500 ms) `Faulted` 상태로 전환한 경우. `Connected`·`Running` 상태에서 모두 발생합니다. `<frames>`는 수신이 끊긴 데이터의 종류 이름과 CAN ID입니다. `tactile_safety_policy` 필드 값이 `StrictSafe`이면 `Running` 상태에서 촉각 데이터 수신이 끊겨도 SDK가 같은 메시지를 log에 남깁니다
- 상태: `Faulted` 상태이고 `error_code` 필드 값은 `403`입니다
- 조치: 통신을 복구한 뒤 `clear_fault()` 함수를 호출합니다

log 메시지의 `no <frames>` 뒤에 `, last RX error: conflicting command`가 붙으면 연결한 뒤 다른 프로그램이 같은
로봇 핸드에 명령을 송신한 경우입니다. 다른 프로그램을 종료한 뒤 `clear_fault()` 함수를 호출하십시오.

```text
[E403] cannot <action>: tactile frames lost (<frames>)
```

- 원인: `connection_mode` 필드 값이 `TactileIncluded`이고 `tactile_safety_policy` 필드 값이 `Safe`나 `StrictSafe`일 때, 촉각 데이터의 수신 상태가 `Lost`인 상태에서 `run()`·`home()` 함수를 호출한 경우
- 상태: 호출은 상태를 변경하지 않으며, lifecycle은 `Connected`입니다
- 조치: 촉각 센서 연결을 확인한 뒤 실패한 함수를 다시 호출합니다. 촉각 데이터 수신이 끊긴 상태에서 액추에이터를 제어하려면 `tactile_safety_policy` 필드를 `LooseSafe`로 설정합니다

```text
[E404] CAN TX failed (errno <number>: <text>)
```

- 원인: 명령 송신이 실패해 제어·통신 루프가 `Faulted` 상태로 전환한 경우. `(errno …)`는 OS가 반환한 오류이며, OS가 오류 번호를 반환하지 않으면 생략됩니다
- 상태: `Faulted` 상태이고 `error_code` 필드 값은 `404`입니다. SDK는 로봇 핸드로의 송신을 중단합니다
- 조치: 통신을 복구한 뒤 `clear_fault()` 함수를 호출합니다

## 6. E5xx 액추에이터

E5xx는 통신은 정상이지만 액추에이터가 응답하지 않거나, 오류를 보고하거나, 요청한 상태에 도달하지 못한 경우입니다.
[`get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics) 함수로 읽은 `actuator_health` 필드에서
액추에이터별 `issue`·`actuator_error_code` 필드를 확인하고([13.9 액추에이터 error code와 issue](#9-액추에이터-error-code와-issue)),
error code별 조치에 적힌 함수를 다시 호출하십시오.

---

```text
[E501] cannot <action>: actuators not responding (<list>)
```

- 원인: 연결 뒤 1 s가 지나도 데이터를 한 번도 송신하지 않은 액추에이터가 있는 상태에서 [`run()`](07_cpp_api_reference/hand.md#handrun)·[`home()`](07_cpp_api_reference/hand.md#handhome)·[`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) 함수를 호출한 경우. `<list>`는 응답하지 않은 액추에이터의 인덱스이고, 응답하지 않은 액추에이터의 `issue` 필드 값은 `NoResponse`입니다
- 상태: 호출은 상태를 변경하지 않습니다. `Faulted` 상태에서 호출한 `clear_fault()` 함수가 실패하면 E501을 원인으로 `Faulted` 상태가 유지됩니다
- 조치: 로봇 핸드의 전원을 켠 직후이면 잠시 뒤 다시 호출합니다. 응답하지 않는 액추에이터를 제외하고 사용하려면 응답하지 않는 액추에이터의 인덱스를 [`HandConfig`](07_cpp_api_reference/types_config.md#handconfig-구조체) 구조체의 `disabled_actuators` 필드에 지정하고 `Hand` 객체를 다시 생성합니다

```text
[E502] cannot <action>: actuator errors (<list>)
```

- 원인: `actuator_safety_policy` 필드 값([`SafetyPolicy`](07_cpp_api_reference/types_config.md#safetypolicy-열거형) 열거형)이 허용하지 않는 오류를 보고한 액추에이터가 있는 상태에서 `run()`·`home()` 함수를 호출한 경우. `<list>`는 액추에이터 인덱스와 오류 이름입니다
- 상태: 호출은 상태를 변경하지 않으며, lifecycle은 `Connected`입니다
- 조치: `clear_fault()` 함수로 액추에이터 오류를 해제한 뒤 실패한 함수를 다시 호출합니다. 오류 이름이 `UnderVoltageError`이면 먼저 로봇 핸드의 전원을 점검합니다. `clear_fault()` 함수가 E506으로 실패하거나 같은 오류가 반복되면 문의하십시오

```text
[E503] cannot run hand: actuators did not reach operation enabled within 4000 ms
```

- 원인: 오류가 없는 액추에이터가 4 s 안에 모두 enable되지 않은 경우. enable되지 않은 액추에이터의 `issue` 필드 값은 `EnableTimeout`입니다
- 상태: SDK가 stop을 확인한 뒤 `Connected` 상태로 전환합니다
- 조치: `run()` 함수를 다시 호출합니다

```text
[E504] homing failed at (<k>/6) <step>: <reason> (actuators <list>)
[E504] cannot home hand: homing failed at (<k>/6) <step> (actuators <list>)
```

- 원인: 호밍의 한 단계가 끝나지 않은 경우. 첫째 줄은 SDK가 남기는 warning log이고, 둘째 줄은 예외의 메시지입니다. `<list>`는 실패한 액추에이터의 인덱스입니다. 실패한 단계별 `<reason>`과 실패한 액추에이터의 `issue` 필드 값은 다음 표와 같습니다
- 상태: `homing_state` 필드 값이 `Failed`가 되고, SDK가 stop을 확인한 뒤 `Connected` 상태로 전환합니다. `auto_home` 필드 값이 `true`이면 `run()` 함수도 E504 예외를 던집니다
- 조치: 원인을 해결한 뒤 `home()` 함수를 다시 호출합니다. 응답하지 않는 액추에이터는 `disabled_actuators` 필드에 지정하고 `Hand` 객체를 다시 생성합니다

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

- 원인: 통신은 정상이지만 액추에이터가 1 s 안에 stop 상태가 되지 않은 경우. SDK는 `Faulted` 상태로 전환한 순간 둘째 줄을 critical log로 남깁니다
- 상태: `Faulted` 상태로 전환하고 `error_code` 필드 값은 `505`입니다. stop을 확인하지 못한 액추에이터의 `issue` 필드 값은 `StopUnconfirmed`입니다
- [`stop()`](07_cpp_api_reference/hand.md#handstop) 함수가 실패한 경우: 첫째 줄의 메시지로 예외를 던집니다. `clear_fault()` 함수를 호출하거나 로봇 핸드의 전원을 차단합니다
- [`disconnect()`](07_cpp_api_reference/hand.md#handdisconnect) 함수가 stop을 확인하지 못한 경우: SDK가 연결을 끊고 lifecycle은 `Disconnected`입니다. `disconnect()` 함수는 `disconnected without stop confirmation: actuators did not stop within 1000 ms` 메시지로 예외를 던집니다
- `run()`·`home()` 함수가 실패해 SDK가 stop을 송신했지만 액추에이터가 1 s 안에 stop 상태가 되지 않은 경우: 원래 실패 메시지 뒤에 `, then actuators did not stop within 1000 ms`가 붙고 error code는 E505입니다

> [!WARNING]
> SDK가 stop을 확인하지 못하면 액추에이터가 마지막 명령을 유지할 수 있습니다.

```text
[E506] actuator errors not cleared in time, <n> actuator(s):
actuator <index> <error> for <ms> ms
```

- 원인: `Running` 상태에서 액추에이터가 오류를 보고하거나 오류 없이 enable이 해제된 뒤, 제한 시간 안에 오류가 해제되고 다시 enable되지 않은 경우. 제한 시간은 100 ms이고, `actuator_safety_policy` 필드 값이 `Safe`일 때의 `UnderVoltageError`만 1 s입니다. SDK는 critical log의 첫 줄 아래에 오류가 해제되지 않은 액추에이터를 한 줄씩 남깁니다
- 상태: `Faulted` 상태이고 `error_code` 필드 값은 `506`입니다. 오류가 해제되지 않은 액추에이터의 `issue` 필드 값은 `ErrorClearFailed`입니다
- 조치: `clear_fault()` 함수를 호출합니다. 오류 이름이 `UnderVoltageError`이면 먼저 로봇 핸드의 전원을 점검합니다. `clear_fault()` 함수가 E506으로 실패하거나 같은 오류가 반복되면 문의하십시오

```text
[E506] cannot clear fault: actuator errors not cleared (<list>)
```

- 원인: `clear_fault()` 함수가 1 s 안에 액추에이터 오류를 해제하지 못한 경우. `actuator_safety_policy` 필드 값이 허용하는 오류만 남았으면 `clear_fault()` 함수는 성공하고 SDK가 warning log를 남깁니다
- 상태: `Connected` 상태에서 호출했으면 `Connected` 상태가 유지되고, `Faulted` 상태에서 호출했으면 E506을 원인으로 `Faulted` 상태가 유지됩니다. 오류가 남은 액추에이터의 `issue` 필드 값은 `ErrorClearFailed`입니다
- 조치: `clear_fault()` 함수를 다시 호출합니다. 오류 이름이 `UnderVoltageError`이면 먼저 로봇 핸드의 전원을 점검합니다. 다시 호출해도 같은 메시지로 실패하면 문의하십시오

```text
[E507] actuator error limit reached (3 of 3), <n> actuator(s) in error:
actuator <index> <error>
```

- 원인: `Running` 상태에서 센 액추에이터 오류가 3번째가 된 경우. SDK는 새로 보고된 오류와 오류 없이 enable이 해제된 경우(`EnableLost`)를 각각 1번으로 셉니다. `actuator_safety_policy` 필드 값이 `Safe`이면 SDK는 `UnderVoltageError`를 세지 않습니다
- 상태: `Faulted` 상태이고 `error_code` 필드 값은 `507`입니다. 3번째 오류가 발생한 순간 오류 상태인 액추에이터의 `issue` 필드 값은 `ErrorLimitReached`입니다
- 조치: `clear_fault()` 함수를 호출합니다. 오류 이름이 `UnderVoltageError`이면 먼저 로봇 핸드의 전원을 점검합니다. `clear_fault()` 함수가 E506으로 실패하거나 같은 오류가 반복되면 문의하십시오. SDK는 `run()`·`home()` 함수로 `Running` 상태를 시작할 때마다 횟수를 0부터 다시 셉니다

## 7. E6xx 제어·통신 루프

```text
[E601] cannot connect hand: failed to start SDK threads (<reason>)
```

- 원인: SDK가 스레드를 생성하지 못한 경우. `<reason>`은 OS가 반환한 오류입니다
- [`connect()`](07_cpp_api_reference/hand.md#handconnect) 함수가 실패한 경우: lifecycle은 `Disconnected`입니다
- [`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) 함수가 실패한 경우: 메시지는 `cannot clear fault`로 시작하고, E601을 원인으로 `Faulted` 상태가 유지됩니다
- 조치: process의 스레드·메모리 한도를 확인한 뒤 실패한 함수를 다시 호출합니다

```text
[E602] control loop terminated, stop sent without confirmation (<reason>)
```

- 원인: 제어·통신 루프가 예외로 종료된 경우. SDK 내부 오류입니다
- 상태: `Faulted` 상태이고 `error_code` 필드 값은 `602`입니다. SDK는 stop을 송신하고 stop을 확인하지 않습니다
- 조치: `clear_fault()` 함수를 호출합니다

## 8. E9xx 예상하지 못한 오류

```text
[E901] cannot <action>: unexpected failure (<detail>)
```

- 원인: SDK 내부에서 예상하지 못한 예외가 발생한 경우. SDK 내부 오류입니다. `<action>`은 실패한 호출이고, `<detail>`은 SDK 내부 예외의 메시지입니다. 메시지가 없는 예외이면 `<detail>`은 `unknown exception`입니다
- 상태: `set_*()`·`reset_tactile_bias()` 함수는 `false`를 반환하고, SDK가 E901 메시지를 warning log로 남깁니다

```text
[E902] cannot <action>: <reason>
```

- 원인: SDK 내부 상태가 예상과 다른 경우. SDK 내부 오류입니다. 원인이 기록되지 않은 `Faulted` 상태에서는 `<reason>`이 괄호 없는 `hand faulted`입니다

## 9. 액추에이터 error code와 issue

[`get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics) 함수로 읽은 `actuator_health` 필드는
액추에이터마다 `issue`·`actuator_error_code` 필드를 포함합니다. 문제가 있는 액추에이터를 출력하는 예는
[6.8.5.1 상태 값](06_cpp_usage_guide.md#851-상태-값)에 있습니다.

### 9.1 액추에이터 error code

`actuator_error_code` 필드의 값은 [`ActuatorErrorCode`](07_cpp_api_reference/types_diagnostics.md#actuatorerrorcode-열거형)
열거형이고, `None`이면 액추에이터에 오류가 없는 상태입니다. 액추에이터가 오류를 보고하면 SDK가
`actuator <index> <name> (0x<code>)` warning log를 남깁니다. 액추에이터 오류는
[`clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) 함수로 해제합니다. `actuator_error_code` 필드 값이
`UnderVoltageError`이면 먼저 로봇 핸드의 전원을 점검합니다. 오류가 해제되지 않거나 같은 오류가 반복되면 문의하십시오.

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
| 표에 없는 값 | 액추에이터가 송신한 코드<br>`to_string()` 함수의 반환값: `"Unknown"`<br>log: `Unknown (0x<code>)` |

### 9.2 액추에이터 issue

`issue` 필드는 SDK가 액추에이터별로 감지해 기록한 문제이고, 값은
[`ActuatorIssue`](07_cpp_api_reference/types_diagnostics.md#actuatorissue-열거형) 열거형입니다.

| 값 | 기록되는 때 | error code |
|---|---|---|
| `NoResponse` | 연결 뒤 1 s가 지나도 데이터를 한 번도 송신하지 않은 경우 | [E501](#6-e5xx-액추에이터) |
| `EnableTimeout` | `run()` 함수가 4 s 안에 enable하지 못한 경우 | [E503](#6-e5xx-액추에이터) |
| `ErrorLimitReached` | `Running` 상태에서 센 액추에이터 오류가 3번째가 된 순간 오류 상태인 경우 | [E507](#6-e5xx-액추에이터) |
| `StopUnconfirmed` | stop 확인이 수신되지 않은 경우 | [E402](#5-e4xx-통신)·[E505](#6-e5xx-액추에이터) |
| `HomingEnableTimeout` · `HomingDisableTimeout` · `HomingReEnableTimeout` | 호밍 1~3단계가 제한 시간 안에 끝나지 않은 경우 | [E504](#6-e5xx-액추에이터) |
| `HomingSetHomeError` · `HomingSetHomeTimeout` | `HomingSetHomeError`: 호밍 6단계에서 액추에이터가 오류를 보고한 경우<br>`HomingSetHomeTimeout`: 호밍 6단계가 제한 시간 안에 끝나지 않은 경우 | [E504](#6-e5xx-액추에이터) |
| `ErrorClearFailed` | `Running` 상태에서 제한 시간 안에 오류가 해제되지 않은 경우<br>`clear_fault()` 함수가 오류를 해제하지 못한 경우 | [E506](#6-e5xx-액추에이터) |
