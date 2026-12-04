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
&nbsp;&nbsp;[**`types/description.hpp`**](07_cpp_api_reference/types_description.md): `HandSide`, `Finger`, `TactileArea`, `HandModel`, `HandDescription`, `get_description()`, `HandInfo`, 배열 규약<br>
&nbsp;&nbsp;[**`types/config.hpp`**](07_cpp_api_reference/types_config.md): `ConnectionMode`, `SafetyPolicy`, `HandConfig`, controller 설정<br>
&nbsp;&nbsp;[**`types/command.hpp`**](07_cpp_api_reference/types_command.md): `CommandMode`, 명령 5종<br>
&nbsp;&nbsp;[**`types/state.hpp`**](07_cpp_api_reference/types_state.md): `HandLifecycle`, `HomingState`, `HandState`, `TactileState`, `Taxels`<br>
&nbsp;&nbsp;[**`types/diagnostics.hpp`**](07_cpp_api_reference/types_diagnostics.md): `Alert`, actuator 오류 코드, `Diagnostics`<br>
&nbsp;&nbsp;[**`types/error.hpp`**](07_cpp_api_reference/types_error.md): `Exception`, `can_reconnect()`, 오류 번호 상수(`types/error_codes.hpp`)<br>
&nbsp;&nbsp;[**`logging/logging.hpp`**](07_cpp_api_reference/logging.md): `LogLevel`, `LogRecord`, logging 함수<br>
&nbsp;&nbsp;[**`version.hpp`**](07_cpp_api_reference/version.md): 버전 상수와 `find_package`

---

## 1. 함수 목록

public 함수 전부입니다. 선언된 파일별로 묶었습니다. 이름은 정규화 표기이며,
`::`가 붙은 것은 그 클래스·struct의 멤버, `::`가 없는 것은 `aidin_hand2` namespace 수준의 자유 함수입니다.

**[`hand/hand_manager.hpp`](07_cpp_api_reference/hand_manager.md)**

| 함수 | 역할 |
|---|---|
| [`HandManager::HandManager()`](07_cpp_api_reference/hand_manager.md#handmanagerhandmanager) | 빈 manager를 만들거나 다른 manager에서 이동 |
| [`HandManager::~HandManager()`](07_cpp_api_reference/hand_manager.md#handmanagerhandmanager-1) | 소유한 hand를 모두 종료 |
| [`HandManager::operator=`](07_cpp_api_reference/hand_manager.md#handmanageroperator) | 이동 대입 |
| [`HandManager::create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate) | `Hand` 생성 |
| [`HandManager::destroy()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy) | `Hand` 하나를 종료하고 handle 무효화 |
| [`HandManager::destroy_all()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy_all) | 소유한 `Hand` 전부 종료 |

**[`hand/hand.hpp`](07_cpp_api_reference/hand.md)**

| 함수 | 역할 |
|---|---|
| [`Hand::connect()`](07_cpp_api_reference/hand.md#handconnect) | CAN에 연결하고 수신 시작 |
| [`Hand::disconnect()`](07_cpp_api_reference/hand.md#handdisconnect) | 필요하면 quick stop한 뒤 연결 끊음 |
| [`Hand::clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) | actuator 오류를 해제하고 `Connected`로 |
| [`Hand::run()`](07_cpp_api_reference/hand.md#handrun) | actuator enable을 확인하고 제어 시작 |
| [`Hand::stop()`](07_cpp_api_reference/hand.md#handstop) | actuator quick stop을 확인하고 `Connected`로 |
| [`Hand::home()`](07_cpp_api_reference/hand.md#handhome) | homing 완료까지 대기 (blocking) |
| [`Hand::set_command(Idle)`](07_cpp_api_reference/hand.md#handset_command) | 출력 0 |
| [`Hand::set_command(JointPositionCommand)`](07_cpp_api_reference/hand.md#handset_command) | joint 위치 목표 |
| [`Hand::set_command(JointImpedanceCommand)`](07_cpp_api_reference/hand.md#handset_command) | joint impedance 목표 |
| [`Hand::set_command(ActuatorPositionCommand)`](07_cpp_api_reference/hand.md#handset_command) | actuator 위치 목표 |
| [`Hand::set_command(ActuatorEffortCommand)`](07_cpp_api_reference/hand.md#handset_command) | actuator effort 목표 |
| [`Hand::get_command_mode()`](07_cpp_api_reference/hand.md#handget_command_mode) | 마지막으로 latch한 명령의 [`CommandMode`](07_cpp_api_reference/types_command.md#enum-commandmode) |
| [`Hand::set_max_effort(double)`](07_cpp_api_reference/hand.md#handset_max_effort) | 공통 effort 상한 |
| [`Hand::set_max_effort(vector<double>)`](07_cpp_api_reference/hand.md#handset_max_effort) | actuator별 effort 상한 |
| [`Hand::get_max_effort()`](07_cpp_api_reference/hand.md#handget_max_effort) | 적용 중인 actuator별 effort 상한 |
| [`Hand::set_controller_config()`](07_cpp_api_reference/hand.md#handset_controller_config) | joint position filter나 joint impedance gain |
| [`Hand::get_joint_position_config()`](07_cpp_api_reference/hand.md#handget_joint_position_config) | 적용 중인 joint position 설정 |
| [`Hand::get_joint_impedance_config()`](07_cpp_api_reference/hand.md#handget_joint_impedance_config) | 적용 중인 joint impedance 설정 |
| [`Hand::set_tactile_bias()`](07_cpp_api_reference/hand.md#handset_tactile_bias) | 지금 tactile 값을 bias로 잡음 |
| [`Hand::reset_tactile_bias()`](07_cpp_api_reference/hand.md#handreset_tactile_bias) | tactile bias를 `0`으로 되돌림 |
| [`Hand::get_tactile_bias()`](07_cpp_api_reference/hand.md#handget_tactile_bias) | 지금 빼고 있는 [`TactileState`](07_cpp_api_reference/types_state.md#tactilestate) |
| [`Hand::get_lifecycle()`](07_cpp_api_reference/hand.md#handget_lifecycle) | 관측된 [`HandLifecycle`](07_cpp_api_reference/types_state.md#enum-handlifecycle) |
| [`Hand::get_state()`](07_cpp_api_reference/hand.md#handget_state) | 최신 [`HandState`](07_cpp_api_reference/types_state.md#handstate) |
| [`Hand::get_state(HandState&)`](07_cpp_api_reference/hand.md#handget_state) | 최신 `HandState`를 넘긴 값에 복사 |
| [`Hand::get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics) | 최신 [`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics) |
| [`Hand::get_diagnostics(Diagnostics&)`](07_cpp_api_reference/hand.md#handget_diagnostics) | 최신 `Diagnostics`를 넘긴 값에 복사 |
| [`Hand::get_hand_info()`](07_cpp_api_reference/hand.md#handget_hand_info) | 로봇 핸드가 알려 준 [`HandInfo`](07_cpp_api_reference/types_description.md#handinfo) |
| [`Hand::get_description()`](07_cpp_api_reference/hand.md#handget_description) | 이 hand 모델의 [`HandDescription`](07_cpp_api_reference/types_description.md#handdescription) |

**[`hand/hand_kinematics.hpp`](07_cpp_api_reference/hand_kinematics.md)**

| 함수 | 역할 |
|---|---|
| [`fk_actuator_to_joint(HandModel, vector<int>)`](07_cpp_api_reference/hand_kinematics.md#fk_actuator_to_joint) | actuator encoder → joint 각도 |
| [`fk_actuator_to_joint(HandModel, vector<int>, vector<double>&)`](07_cpp_api_reference/hand_kinematics.md#fk_actuator_to_joint) | actuator encoder → joint 각도, 결과를 넘긴 vector에 씀 |
| [`ik_joint_to_actuator(HandModel, vector<double>)`](07_cpp_api_reference/hand_kinematics.md#ik_joint_to_actuator) | active joint 각도 → actuator encoder |
| [`ik_joint_to_actuator(HandModel, vector<double>, vector<int>&)`](07_cpp_api_reference/hand_kinematics.md#ik_joint_to_actuator) | active joint 각도 → actuator encoder, 결과를 넘긴 vector에 씀 |

**[`types/description.hpp`](07_cpp_api_reference/types_description.md)**

| 함수 | 역할 |
|---|---|
| [`to_string(Finger)`](07_cpp_api_reference/types_description.md#enum-finger) | finger 이름 |
| [`to_string(TactileArea)`](07_cpp_api_reference/types_description.md#enum-tactilearea) | tactile 영역 이름 |
| [`to_string(HandModel)`](07_cpp_api_reference/types_description.md#to_string) | `HandModel` → 문자열 |
| [`parse_hand_model()`](07_cpp_api_reference/types_description.md#parse_hand_model) | 문자열 → `HandModel` |
| [`get_description()`](07_cpp_api_reference/types_description.md#get_description) | `HandModel` → `HandDescription` |

**[`types/config.hpp`](07_cpp_api_reference/types_config.md)**

| 함수 | 역할 |
|---|---|
| [`to_string(ConnectionMode)`](07_cpp_api_reference/types_config.md#enum-connectionmode) | 연결 방식 이름 |
| [`to_string(SafetyPolicy)`](07_cpp_api_reference/types_config.md#enum-safetypolicy) | 안전 정책 이름 |
| [`HandConfig::HandConfig()`](07_cpp_api_reference/types_config.md#handconfighandconfig) | 필수 필드를 받고 나머지를 기본값으로 채운 config |
| [`JointImpedanceConfig::JointImpedanceConfig(HandDescription)`](07_cpp_api_reference/types_config.md#jointimpedanceconfigjointimpedanceconfig) | 모델 기본값으로 채운 joint impedance 설정 |

**[`types/command.hpp`](07_cpp_api_reference/types_command.md)**

| 함수 | 역할 |
|---|---|
| [`to_string(CommandMode)`](07_cpp_api_reference/types_command.md#enum-commandmode) | 명령 종류 이름 |
| [`JointPositionCommand::JointPositionCommand(HandDescription)`](07_cpp_api_reference/types_command.md#jointpositioncommandjointpositioncommand) | `target`이 active joint 수만큼의 `0`인 명령 |
| [`JointPositionCommand::clamp(HandDescription)`](07_cpp_api_reference/types_command.md#jointpositioncommandclamp) | target을 동작 범위 안으로 투영 |
| [`JointImpedanceCommand::JointImpedanceCommand(HandDescription)`](07_cpp_api_reference/types_command.md#jointimpedancecommandjointimpedancecommand) | `target`이 active joint 수만큼의 `0`인 명령 |
| [`JointImpedanceCommand::clamp(HandDescription)`](07_cpp_api_reference/types_command.md#jointimpedancecommandclamp) | target을 동작 범위 안으로 투영 |
| [`ActuatorPositionCommand::ActuatorPositionCommand(HandDescription)`](07_cpp_api_reference/types_command.md#actuatorpositioncommandactuatorpositioncommand) | `target`이 actuator 수만큼의 `0`인 명령 |
| [`ActuatorEffortCommand::ActuatorEffortCommand(HandDescription)`](07_cpp_api_reference/types_command.md#actuatoreffortcommandactuatoreffortcommand) | `target`이 actuator 수만큼의 `0`인 명령 |

**[`types/state.hpp`](07_cpp_api_reference/types_state.md)**

| 함수 | 역할 |
|---|---|
| [`to_string(HandLifecycle)`](07_cpp_api_reference/types_state.md#enum-handlifecycle) | lifecycle 이름 |
| [`to_string(HomingState)`](07_cpp_api_reference/types_state.md#enum-homingstate) | homing 상태 이름 |
| [`to_string(SetpointMode)`](07_cpp_api_reference/types_state.md#enum-setpointmode) | actuator에 보낸 값의 종류 이름 |
| [`to_string(CommandSource)`](07_cpp_api_reference/types_state.md#enum-commandsource) | 제어 주체 이름 |
| [`HandState::HandState(HandDescription)`](07_cpp_api_reference/types_state.md#handstatehandstate) | 모델의 길이로 배열을 만든 `HandState` |
| [`TactileState::operator[]`](07_cpp_api_reference/types_state.md#tactilestate) | tactile 영역 하나의 [`Taxels`](07_cpp_api_reference/types_state.md#taxels) |
| [`Taxels::operator[]`](07_cpp_api_reference/types_state.md#taxels) | 영역 안 taxel 하나의 값 |

**[`types/diagnostics.hpp`](07_cpp_api_reference/types_diagnostics.md)**

| 함수 | 역할 |
|---|---|
| [`to_string(Alert)`](07_cpp_api_reference/types_diagnostics.md#enum-alert) | 진단 요약 이름 |
| [`to_string(ActuatorErrorCode)`](07_cpp_api_reference/types_diagnostics.md#enum-actuatorerrorcode) | actuator 오류 코드 이름 |
| [`to_string(ActuatorIssue)`](07_cpp_api_reference/types_diagnostics.md#enum-actuatorissue) | SDK가 기록한 문제 이름 |
| [`Diagnostics::Diagnostics(HandDescription)`](07_cpp_api_reference/types_diagnostics.md#diagnosticsdiagnostics) | 모델의 길이로 배열을 만든 `Diagnostics` |

**[`types/error.hpp`](07_cpp_api_reference/types_error.md)**

| 함수 | 역할 |
|---|---|
| [`Exception::Exception()`](07_cpp_api_reference/types_error.md#exceptionexception) | 로봇 핸드·오류 번호와 message로 예외 생성 |
| [`Exception::code()`](07_cpp_api_reference/types_error.md#exceptioncode) | 오류 번호 반환 |
| [`can_reconnect()`](07_cpp_api_reference/types_error.md#can_reconnect) | 다시 연결하면 나아질 수 있는 실패인지 |

**[`logging/logging.hpp`](07_cpp_api_reference/logging.md)**

| 함수 | 역할 |
|---|---|
| [`set_log_level()`](07_cpp_api_reference/logging.md#set_log_level) | console sink의 최소 level |
| [`set_log_to_console()`](07_cpp_api_reference/logging.md#set_log_to_console) | console sink on/off |
| [`set_log_to_file()`](07_cpp_api_reference/logging.md#set_log_to_file) | file sink on/off |
| [`set_log_directory()`](07_cpp_api_reference/logging.md#set_log_directory) | log 파일을 쓰는 폴더 |
| [`flush_log()`](07_cpp_api_reference/logging.md#flush_log) | 남은 log 내보내기 |
| [`set_log_callback()`](07_cpp_api_reference/logging.md#set_log_callback) | 애플리케이션 logger로 중계 |

## 2. 타입 목록

enum·struct·class·alias 전부입니다. 선언된 파일별로 묶었습니다.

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
| [`HandSide`](07_cpp_api_reference/types_description.md#enum-handside) | enum | 왼손 / 오른손 |
| [`Finger`](07_cpp_api_reference/types_description.md#enum-finger) | enum | finger 종류 |
| [`TactileArea`](07_cpp_api_reference/types_description.md#enum-tactilearea) | enum | tactile 영역 종류 |
| [`HandModel`](07_cpp_api_reference/types_description.md#enum-handmodel) | enum | 로봇 핸드 모델 |
| [`HandDescription`](07_cpp_api_reference/types_description.md#handdescription) | struct | 모델의 배열 길이·순서·이름 |
| [`HandInfo`](07_cpp_api_reference/types_description.md#handinfo) | struct | 로봇 핸드가 알려 준 정보 |

**[`types/config.hpp`](07_cpp_api_reference/types_config.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| [`ConnectionMode`](07_cpp_api_reference/types_config.md#enum-connectionmode) | enum | SDK가 쓰는 CAN 프레임 |
| [`SafetyPolicy`](07_cpp_api_reference/types_config.md#enum-safetypolicy) | enum | actuator 오류와 tactile 프레임 끊김을 다루는 엄격도 |
| [`HandConfig`](07_cpp_api_reference/types_config.md#handconfig) | struct | [`HandManager::create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate)에 넘기는 설정 |
| [`JointPositionConfig`](07_cpp_api_reference/types_config.md#jointpositionconfig) | struct | joint position controller의 filter 설정 |
| [`JointImpedanceConfig`](07_cpp_api_reference/types_config.md#jointimpedanceconfig) | struct | joint impedance controller의 gain 설정 |

**[`types/command.hpp`](07_cpp_api_reference/types_command.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| [`CommandMode`](07_cpp_api_reference/types_command.md#enum-commandmode) | enum | 활성 controller |
| [`Idle`](07_cpp_api_reference/types_command.md#idle) | struct | 모든 actuator의 effort를 `0`으로 |
| [`JointPositionCommand`](07_cpp_api_reference/types_command.md#jointpositioncommand) | struct | joint 위치 목표 |
| [`JointImpedanceCommand`](07_cpp_api_reference/types_command.md#jointimpedancecommand) | struct | joint impedance 목표 |
| [`ActuatorPositionCommand`](07_cpp_api_reference/types_command.md#actuatorpositioncommand) | struct | actuator 위치 목표 |
| [`ActuatorEffortCommand`](07_cpp_api_reference/types_command.md#actuatoreffortcommand) | struct | actuator effort 목표 |

**[`types/state.hpp`](07_cpp_api_reference/types_state.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| [`HandLifecycle`](07_cpp_api_reference/types_state.md#enum-handlifecycle) | enum | `Hand`의 상태 4개 |
| [`HomingState`](07_cpp_api_reference/types_state.md#enum-homingstate) | enum | 원점 상태 |
| [`SetpointMode`](07_cpp_api_reference/types_state.md#enum-setpointmode) | enum | actuator에 보낸 값의 종류 |
| [`CommandSource`](07_cpp_api_reference/types_state.md#enum-commandsource) | enum | 이번 cycle의 제어 주체 |
| [`HandState`](07_cpp_api_reference/types_state.md#handstate) | struct | [`Hand::get_state()`](07_cpp_api_reference/hand.md#handget_state)가 반환하는 값 |
| [`ActuatorState`](07_cpp_api_reference/types_state.md#actuatorstate) | struct | actuator마다 위치·속도·전류 |
| [`JointState`](07_cpp_api_reference/types_state.md#jointstate) | struct | joint마다 각도·속도·추정 토크 |
| [`TactileState`](07_cpp_api_reference/types_state.md#tactilestate) | class | tactile 센서의 raw 값 |
| [`Taxels`](07_cpp_api_reference/types_state.md#taxels) | class | tactile 영역 하나의 값을 읽는 view |
| [`CommandedState`](07_cpp_api_reference/types_state.md#commandedstate) | struct | 이번 cycle의 명령과 actuator에 보낸 값 |

**[`types/diagnostics.hpp`](07_cpp_api_reference/types_diagnostics.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| [`Alert`](07_cpp_api_reference/types_diagnostics.md#enum-alert) | enum | 진단 전체를 요약한 값 하나 |
| [`ActuatorErrorCode`](07_cpp_api_reference/types_diagnostics.md#enum-actuatorerrorcode) | enum | actuator가 보고한 오류 코드 |
| [`ActuatorIssue`](07_cpp_api_reference/types_diagnostics.md#enum-actuatorissue) | enum | SDK가 actuator에 대해 기록한 문제 |
| [`ActuatorHealth`](07_cpp_api_reference/types_diagnostics.md#actuatorhealth) | struct | actuator 하나의 enable·issue·오류 코드 |
| [`LoopHealth`](07_cpp_api_reference/types_diagnostics.md#loophealth) | struct | 제어·통신 루프의 주기와 계산 시간 |
| [`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics) | struct | [`Hand::get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics)가 반환하는 값 |

**[`types/error.hpp`](07_cpp_api_reference/types_error.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| [`Exception`](07_cpp_api_reference/types_error.md#exception--stdruntime_error) | class | public 호출이 던지는 예외 |
| [`error_code`](07_cpp_api_reference/types_error.md#namespace-error_code) | namespace | 오류 번호 상수 |

**[`logging/logging.hpp`](07_cpp_api_reference/logging.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| [`LogLevel`](07_cpp_api_reference/logging.md#enum-loglevel) | enum | log level |
| [`LogRecord`](07_cpp_api_reference/logging.md#logrecord) | struct | callback이 받는 log 한 줄 |
| [`LogCallback`](07_cpp_api_reference/logging.md#타입-별칭) | alias | callback 형태 |

**[`version.hpp`](07_cpp_api_reference/version.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| 버전 상수 | `constexpr` | `kVersionMajor`·`kVersionMinor`·`kVersionPatch`·`kVersionString` |
