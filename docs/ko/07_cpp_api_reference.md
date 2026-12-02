[← AIDIN Hand Gen2 SDK](../../README.ko.md) | [English](../en/07_cpp_api_reference.md) | 한국어

# C++ API 레퍼런스

Public 심볼을 header 파일 단위로 정리했습니다. 함수는 선언과 계약을, struct는 필드 표를
싣습니다. 쓰는 순서와 배경은 [C++ 사용 가이드](06_cpp_usage_guide.md), 오류 번호별 조치는
[오류 메시지](13_error_messages.md)에 있습니다.

```cpp
#include <aidin_hand2/aidin_hand2.hpp>   // public 심볼 전부, namespace aidin_hand2
namespace ah2 = aidin_hand2;             // 이 문서의 예제 alias
```

함수 항목은 **Parameters → Returns → Throws → Preconditions → Postconditions → Notes** 순서로
쓰고, 해당 없는 줄은 비웁니다.

## 목차

&nbsp;&nbsp;[**1. 함수 목록**](#1-함수-목록)<br>
&nbsp;&nbsp;[**2. 타입 목록**](#2-타입-목록)

header 파일별 문서는 다음과 같습니다.

&nbsp;&nbsp;[**`hand/hand_manager.hpp`**](07_cpp_api_reference/hand_manager.md): `HandManager`<br>
&nbsp;&nbsp;[**`hand/hand.hpp`**](07_cpp_api_reference/hand.md): `Hand`<br>
&nbsp;&nbsp;[**`hand/hand_kinematics.hpp`**](07_cpp_api_reference/hand_kinematics.md): FK / IK<br>
&nbsp;&nbsp;[**`types/description.hpp`**](07_cpp_api_reference/types_description.md): 상수, `HandSide`, `HandModel`, `Finger`, 배열 규약<br>
&nbsp;&nbsp;[**`types/config.hpp`**](07_cpp_api_reference/types_config.md): `HandConfig`, `ControllerConfig`<br>
&nbsp;&nbsp;[**`types/command.hpp`**](07_cpp_api_reference/types_command.md): `CommandMode`, 명령 5종<br>
&nbsp;&nbsp;[**`types/state.hpp`**](07_cpp_api_reference/types_state.md): `HandLifecycle`, `HomingState`, `HandState`, `ActuatorFault`<br>
&nbsp;&nbsp;[**`types/diagnostics.hpp`**](07_cpp_api_reference/types_diagnostics.md): `Diagnostics`<br>
&nbsp;&nbsp;[**`types/error.hpp`**](07_cpp_api_reference/types_error.md): `ErrorKind`, `Exception`, 오류 번호 상수(`types/error_codes.hpp`)<br>
&nbsp;&nbsp;[**`logging/logging.hpp`**](07_cpp_api_reference/logging.md): `LogLevel`, logging 함수<br>
&nbsp;&nbsp;[**`version.hpp`**](07_cpp_api_reference/version.md): 버전 상수와 `find_package`

---

## 1. 함수 목록

public 함수 전부입니다. 선언된 파일별로 묶었습니다. 이름은 정규화 표기이며,
`::`가 붙은 것은 그 클래스·struct의 멤버, `::`가 없는 것은 `aidin_hand2` namespace 수준의 자유 함수입니다.

**[`hand/hand_manager.hpp`](07_cpp_api_reference/hand_manager.md)**

| 함수 | 역할 |
|---|---|
| [`HandManager::HandManager()`](07_cpp_api_reference/hand_manager.md#handmanagerhandmanager) | 빈 manager를 만들거나 다른 manager에서 이동 |
| [`HandManager::~HandManager()`](07_cpp_api_reference/hand_manager.md#handmanagerhandmanager-1) | 소유한 hand를 모두 quick stop 후 종료 |
| [`HandManager::operator=`](07_cpp_api_reference/hand_manager.md#handmanageroperator) | 이동 대입 |
| [`HandManager::create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate) | config를 검증하고 `Hand` 생성 |
| [`HandManager::destroy()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy) | `Hand` 하나를 종료하고 handle 무효화 |
| [`HandManager::destroy_all()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy_all) | 소유한 `Hand` 전부 종료 |

**[`hand/hand.hpp`](07_cpp_api_reference/hand.md)**

| 함수 | 역할 |
|---|---|
| [`Hand::connect()`](07_cpp_api_reference/hand.md#handconnect) | CAN 연결 및 state 수신 시작 |
| [`Hand::disconnect()`](07_cpp_api_reference/hand.md#handdisconnect) | actuator quick stop 후 CAN 연결 종료 |
| [`Hand::reconnect()`](07_cpp_api_reference/hand.md#handreconnect) | fault 뒤 CAN 재연결 |
| [`Hand::run()`](07_cpp_api_reference/hand.md#handrun) | actuator enable을 확인하고 제어 시작 |
| [`Hand::stop()`](07_cpp_api_reference/hand.md#handstop) | actuator quick stop |
| [`Hand::home()`](07_cpp_api_reference/hand.md#handhome) | homing 완료까지 대기 (blocking) |
| [`Hand::set_command(Idle)`](07_cpp_api_reference/hand.md#handset_command) | 출력 0 |
| [`Hand::set_command(JointPositionCommand)`](07_cpp_api_reference/hand.md#handset_command) | joint 위치 목표 |
| [`Hand::set_command(JointImpedanceCommand)`](07_cpp_api_reference/hand.md#handset_command) | joint impedance 목표 |
| [`Hand::set_command(ActuatorPositionCommand)`](07_cpp_api_reference/hand.md#handset_command) | actuator 위치 목표 |
| [`Hand::set_command(ActuatorEffortCommand)`](07_cpp_api_reference/hand.md#handset_command) | actuator effort 목표 |
| [`Hand::set_max_effort(double)`](07_cpp_api_reference/hand.md#handset_max_effort) | 공통 effort 상한 |
| [`Hand::set_max_effort(array<double, 16>)`](07_cpp_api_reference/hand.md#handset_max_effort) | actuator별 effort 상한 |
| [`Hand::get_max_effort()`](07_cpp_api_reference/hand.md#handget_max_effort) | 적용 중인 actuator별 effort 상한 |
| [`Hand::set_controller_config()`](07_cpp_api_reference/hand.md#handset_controller_config) | 위치 filter와 impedance gain |
| [`Hand::get_controller_config()`](07_cpp_api_reference/hand.md#handget_controller_config) | 적용 중인 위치 filter와 impedance gain |
| [`Hand::set_tactile_bias()`](07_cpp_api_reference/hand.md#handset_tactile_bias) | 지금 tactile 값을 bias로 잡음 |
| [`Hand::reset_tactile_bias()`](07_cpp_api_reference/hand.md#handreset_tactile_bias) | tactile bias를 `0`으로 되돌림 |
| [`Hand::get_tactile_bias()`](07_cpp_api_reference/hand.md#handget_tactile_bias) | 지금 빼고 있는 [`TactileState`](07_cpp_api_reference/types_state.md#tactilestate) |
| [`Hand::get_state()`](07_cpp_api_reference/hand.md#handget_state) | 최신 [`HandState`](07_cpp_api_reference/types_state.md#handstate) |
| [`Hand::get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics) | 최신 [`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics) |
| [`Hand::get_command_mode()`](07_cpp_api_reference/hand.md#handget_command_mode) | 지금 활성인 [`CommandMode`](07_cpp_api_reference/types_command.md#enum-commandmode) |

**[`hand/hand_kinematics.hpp`](07_cpp_api_reference/hand_kinematics.md)**

| 함수 | 역할 |
|---|---|
| [`fk_actuator_to_joint()`](07_cpp_api_reference/hand_kinematics.md#fk_actuator_to_joint) | actuator encoder 16개 → joint 21개 |
| [`ik_joint_to_actuator()`](07_cpp_api_reference/hand_kinematics.md#ik_joint_to_actuator) | active joint 16개 → actuator encoder 16개 |

**[`types/description.hpp`](07_cpp_api_reference/types_description.md)**

| 함수 | 역할 |
|---|---|
| [`parse_hand_model()`](07_cpp_api_reference/types_description.md#parse_hand_model) | 문자열 → `HandModel` |
| [`to_string()`](07_cpp_api_reference/types_description.md#to_string) | `HandModel` → 문자열 |

**[`types/config.hpp`](07_cpp_api_reference/types_config.md)**

| 함수 | 역할 |
|---|---|
| [`HandConfig::HandConfig()`](07_cpp_api_reference/types_config.md#handconfighandconfig) | 기본값으로 채운 config |

**[`types/command.hpp`](07_cpp_api_reference/types_command.md)**

| 함수 | 역할 |
|---|---|
| [`JointPositionCommand::clamp()`](07_cpp_api_reference/types_command.md#jointpositioncommandclamp) | target을 joint limit 안으로 조정 |
| [`JointImpedanceCommand::clamp()`](07_cpp_api_reference/types_command.md#jointimpedancecommandclamp) | target을 joint limit 안으로 조정 |
| [`to_string(CommandMode)`](07_cpp_api_reference/types_command.md#enum-commandmode) | 명령 종류 이름 |

**[`types/state.hpp`](07_cpp_api_reference/types_state.md)**

| 함수 | 역할 |
|---|---|
| [`to_string(HandLifecycle)`](07_cpp_api_reference/types_state.md#enum-handlifecycle) | lifecycle 이름 |
| [`to_string(HomingState)`](07_cpp_api_reference/types_state.md#enum-homingstate) | homing 상태 이름 |
| [`to_string(ActuatorFault)`](07_cpp_api_reference/types_state.md#enum-actuatorfault) | actuator 오류 코드 이름 |
| [`to_string(CommandSource)`](07_cpp_api_reference/types_state.md#enum-commandsource) | 제어 주체 이름 |
| [`to_string(OutputType)`](07_cpp_api_reference/types_state.md#enum-outputtype) | `controller_output` 값의 종류 이름 |

**[`types/error.hpp`](07_cpp_api_reference/types_error.md)**

| 함수 | 역할 |
|---|---|
| [`to_string(ErrorKind)`](07_cpp_api_reference/types_error.md#enum-errorkind) | 실패 분류 이름 |
| [`kind_of()`](07_cpp_api_reference/types_error.md#kind_of) | 오류 번호가 속한 `ErrorKind` |
| [`Exception::Exception()`](07_cpp_api_reference/types_error.md#exceptionexception) | 로봇 핸드·오류 번호나 분류와 message로 예외 생성 |
| [`Exception::kind()`](07_cpp_api_reference/types_error.md#exceptionkind) | `ErrorKind` 반환 |
| [`Exception::code()`](07_cpp_api_reference/types_error.md#exceptioncode) | 오류 번호 반환 |

**[`logging/logging.hpp`](07_cpp_api_reference/logging.md)**

| 함수 | 역할 |
|---|---|
| [`set_log_level()`](07_cpp_api_reference/logging.md#set_log_level) | console sink level |
| [`set_log_to_console()`](07_cpp_api_reference/logging.md#set_log_to_console) | console sink on/off |
| [`set_log_to_file()`](07_cpp_api_reference/logging.md#set_log_to_file) | rotating file sink |
| [`set_log_callback()`](07_cpp_api_reference/logging.md#set_log_callback) | 애플리케이션 logger로 중계 |
| [`flush_log()`](07_cpp_api_reference/logging.md#flush_log) | 남은 log 내보내기 |

## 2. 타입 목록

enum·struct·class·alias 전부입니다. 선언된 파일별로 묶고, 중첩 타입은 `::`로 밝힙니다.

**[`hand/hand_manager.hpp`](07_cpp_api_reference/hand_manager.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| [`HandManager`](07_cpp_api_reference/hand_manager.md#handmanager) | class | hand 자원을 만들고 소유하는 move-only 타입 |

**[`hand/hand.hpp`](07_cpp_api_reference/hand.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| [`Hand`](07_cpp_api_reference/hand.md#hand) | class | 연결·제어·조회를 하는 handle |

**[`types/description.hpp`](07_cpp_api_reference/types_description.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| [상수](07_cpp_api_reference/types_description.md#상수) | `constexpr` | actuator·joint·tactile 개수 |
| [`HandSide`](07_cpp_api_reference/types_description.md#enum-handside) | enum | 왼손 / 오른손 |
| [`HandModel`](07_cpp_api_reference/types_description.md#enum-handmodel) | enum | 로봇 핸드 모델 |
| [`Finger`](07_cpp_api_reference/types_description.md#enum-finger) | enum | tactile finger 인덱스 |

**[`types/config.hpp`](07_cpp_api_reference/types_config.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| [`HandConfig`](07_cpp_api_reference/types_config.md#handconfig) | struct | [`HandManager::create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate)에 넘기는 설정 |
| [`ControllerConfig`](07_cpp_api_reference/types_config.md#controllerconfig) | struct | [`Hand::set_controller_config()`](07_cpp_api_reference/hand.md#handset_controller_config)로 바꾸는 tuning |
| [`ControllerConfig::JointPositionController`](07_cpp_api_reference/types_config.md#controllerconfigjointpositioncontroller) | struct | 위치 filter 설정 |
| [`ControllerConfig::JointImpedanceController`](07_cpp_api_reference/types_config.md#controllerconfigjointimpedancecontroller) | struct | impedance gain 설정 |

**[`types/command.hpp`](07_cpp_api_reference/types_command.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| [`CommandMode`](07_cpp_api_reference/types_command.md#enum-commandmode) | enum | 활성 controller |
| [`Idle`](07_cpp_api_reference/types_command.md#idle) | struct | 무토크 |
| [`JointPositionCommand`](07_cpp_api_reference/types_command.md#jointpositioncommand) | struct | joint 위치 목표 |
| [`JointImpedanceCommand`](07_cpp_api_reference/types_command.md#jointimpedancecommand) | struct | joint impedance 목표 |
| [`ActuatorPositionCommand`](07_cpp_api_reference/types_command.md#actuatorpositioncommand) | struct | actuator 위치 목표 |
| [`ActuatorEffortCommand`](07_cpp_api_reference/types_command.md#actuatoreffortcommand) | struct | actuator effort 목표 |

**[`types/state.hpp`](07_cpp_api_reference/types_state.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| [`HandLifecycle`](07_cpp_api_reference/types_state.md#enum-handlifecycle) | enum | 손의 상태 5개 |
| [`HomingState`](07_cpp_api_reference/types_state.md#enum-homingstate) | enum | 원점 상태 |
| [`ActuatorFault`](07_cpp_api_reference/types_state.md#enum-actuatorfault) | enum | actuator 오류 코드 |
| [`CommandSource`](07_cpp_api_reference/types_state.md#enum-commandsource) | enum | 이번 cycle의 제어 주체 |
| [`OutputType`](07_cpp_api_reference/types_state.md#enum-outputtype) | enum | `controller_output` 값의 종류 |
| [`HandState`](07_cpp_api_reference/types_state.md#handstate) | struct | [`Hand::get_state()`](07_cpp_api_reference/hand.md#handget_state)가 반환하는 값 |
| [`ActuatorState`](07_cpp_api_reference/types_state.md#actuatorstate) | struct | actuator 16개의 위치·속도·전류 |
| [`JointState`](07_cpp_api_reference/types_state.md#jointstate) | struct | joint 21개의 각도·속도·추정 토크 |
| [`TactileState`](07_cpp_api_reference/types_state.md#tactilestate) | struct | 촉각 센서 값 |
| [`CommandedState`](07_cpp_api_reference/types_state.md#commandedstate) | struct | 이번 cycle의 명령 입력과 출력 |
| [`ActuatorHealth`](07_cpp_api_reference/types_state.md#actuatorhealth) | struct | actuator별 enable·fault |

**[`types/diagnostics.hpp`](07_cpp_api_reference/types_diagnostics.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| [`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics) | struct | [`Hand::get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics)가 반환하는 값 |

**[`types/error.hpp`](07_cpp_api_reference/types_error.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| [`ErrorKind`](07_cpp_api_reference/types_error.md#enum-errorkind) | enum | 실패 분류 |
| [`Exception`](07_cpp_api_reference/types_error.md#exception--stdruntime_error) | class | public 호출이 던지는 예외 |
| [`error_code`](07_cpp_api_reference/types_error.md#namespace-error_code) | namespace | 오류 번호 상수 |

**[`logging/logging.hpp`](07_cpp_api_reference/logging.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| [`LogLevel`](07_cpp_api_reference/logging.md#enum-loglevel) | enum | log level |
| [`LogCallback`](07_cpp_api_reference/logging.md#타입-별칭) | alias | 콜백 형태 |

**[`version.hpp`](07_cpp_api_reference/version.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| 버전 상수 | `constexpr` | `kVersionMajor`·`kVersionMinor`·`kVersionPatch`·`kVersionString` |
