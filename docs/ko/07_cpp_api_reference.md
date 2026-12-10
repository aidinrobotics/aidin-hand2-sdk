[← AIDIN Hand Gen2 SDK](../../README.ko.md) | [English](../en/07_cpp_api_reference.md) | 한국어

# C++ API 레퍼런스

Public 심볼을 header 파일 단위로 정리했습니다. 함수는 선언과 계약을, 구조체는 필드 표를
싣습니다. 사용 순서와 배경은 [C++ 사용 가이드](06_cpp_usage_guide.md), error code별 조치는
[오류 메시지](13_error_messages.md)에 있습니다.

```cpp
#include <aidin_hand2/aidin_hand2.hpp>   // public 심볼 전부, namespace aidin_hand2
namespace ah2 = aidin_hand2;             // 이 문서의 예제 alias
```

## 목차

&nbsp;&nbsp;[**1. 함수 목록**](#1-함수-목록)<br>
&nbsp;&nbsp;[**2. 타입 목록**](#2-타입-목록)

header 파일별 문서는 다음과 같습니다.

&nbsp;&nbsp;[**`hand/hand_manager.hpp`**](07_cpp_api_reference/hand_manager.md): `HandManager`<br>
&nbsp;&nbsp;[**`hand/hand.hpp`**](07_cpp_api_reference/hand.md): `Hand`<br>
&nbsp;&nbsp;[**`hand/hand_kinematics.hpp`**](07_cpp_api_reference/hand_kinematics.md): FK / IK<br>
&nbsp;&nbsp;[**`types/description.hpp`**](07_cpp_api_reference/types_description.md): `HandModel`, `HandDescription`, `HandInfo`, 배열 규약<br>
&nbsp;&nbsp;[**`types/config.hpp`**](07_cpp_api_reference/types_config.md): `HandConfig`, controller 설정<br>
&nbsp;&nbsp;[**`types/command.hpp`**](07_cpp_api_reference/types_command.md): `CommandMode`, 명령 5종<br>
&nbsp;&nbsp;[**`types/state.hpp`**](07_cpp_api_reference/types_state.md): `HandLifecycle`, `HandState`<br>
&nbsp;&nbsp;[**`types/diagnostics.hpp`**](07_cpp_api_reference/types_diagnostics.md): `Diagnostics`<br>
&nbsp;&nbsp;[**`types/error.hpp`**](07_cpp_api_reference/types_error.md): `Exception`, error code 상수<br>
&nbsp;&nbsp;[**`logging/logging.hpp`**](07_cpp_api_reference/logging.md): logging 함수<br>
&nbsp;&nbsp;[**`version.hpp`**](07_cpp_api_reference/version.md): 버전 상수

---

## 1. 함수 목록

public 함수 전부입니다. 선언된 파일별로 묶었습니다.

**[`hand/hand_manager.hpp`](07_cpp_api_reference/hand_manager.md)**

| 함수 | 역할 |
|---|---|
| [`HandManager::HandManager()`](07_cpp_api_reference/hand_manager.md#handmanagerhandmanager) | 빈 manager를 만들거나 다른 manager에서 이동 |
| [`HandManager::~HandManager()`](07_cpp_api_reference/hand_manager.md#handmanagerhandmanager-1) | 소유한 hand를 모두 종료 |
| [`HandManager::operator=`](07_cpp_api_reference/hand_manager.md#handmanageroperator) | 이동 대입 |
| [`HandManager::create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate) | `Hand` 생성 |
| [`HandManager::destroy()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy) | `Hand` 객체 하나를 종료하고 핸들 무효화 |
| [`HandManager::destroy_all()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy_all) | 소유한 `Hand` 전부 종료 |

**[`hand/hand.hpp`](07_cpp_api_reference/hand.md)**

| 함수 | 역할 |
|---|---|
| [`Hand::connect()`](07_cpp_api_reference/hand.md#handconnect) | CAN에 연결하고 수신 시작 |
| [`Hand::disconnect()`](07_cpp_api_reference/hand.md#handdisconnect) | `Running` 상태이면 stop한 뒤 연결 해제 |
| [`Hand::run()`](07_cpp_api_reference/hand.md#handrun) | 액추에이터 enable을 확인하고 제어 시작 |
| [`Hand::stop()`](07_cpp_api_reference/hand.md#handstop) | 액추에이터의 stop을 확인하고 `Connected`로 |
| [`Hand::home()`](07_cpp_api_reference/hand.md#handhome) | 호밍 완료까지 대기 (blocking) |
| [`Hand::clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) | 액추에이터 오류를 해제하고 `Connected`로 |
| [`Hand::set_command()`](07_cpp_api_reference/hand.md#handset_command) | 명령 5종 중 하나를 전달하고 controller 선택 |
| [`Hand::get_command_mode()`](07_cpp_api_reference/hand.md#handget_command_mode) | 마지막으로 받은 명령의 [`CommandMode`](07_cpp_api_reference/types_command.md#commandmode-열거형) |
| [`Hand::set_max_effort()`](07_cpp_api_reference/hand.md#handset_max_effort) | 공통 또는 액추에이터별 effort 상한 |
| [`Hand::get_max_effort()`](07_cpp_api_reference/hand.md#handget_max_effort) | 적용 중인 액추에이터별 effort 상한 |
| [`Hand::set_controller_config()`](07_cpp_api_reference/hand.md#handset_controller_config) | joint position 필터나 joint impedance gain |
| [`Hand::get_joint_position_config()`](07_cpp_api_reference/hand.md#handget_joint_position_config) | 적용 중인 joint position controller 설정 |
| [`Hand::get_joint_impedance_config()`](07_cpp_api_reference/hand.md#handget_joint_impedance_config) | 적용 중인 joint impedance controller 설정 |
| [`Hand::set_workspace_clamp()`](07_cpp_api_reference/hand.md#handset_workspace_clamp) | 동작 범위 밖 관절 명령을 범위 안으로 옮기는 방식 |
| [`Hand::get_workspace_clamp()`](07_cpp_api_reference/hand.md#handget_workspace_clamp) | 적용 중인 동작 범위 clamp 방식 |
| [`Hand::set_tactile_bias()`](07_cpp_api_reference/hand.md#handset_tactile_bias) | 다음 주기의 촉각 raw 값을 bias로 설정 |
| [`Hand::reset_tactile_bias()`](07_cpp_api_reference/hand.md#handreset_tactile_bias) | 촉각 bias를 `0`으로 초기화 |
| [`Hand::get_tactile_bias()`](07_cpp_api_reference/hand.md#handget_tactile_bias) | 설정된 촉각 bias, [`TactileState`](07_cpp_api_reference/types_state.md#tactilestate-클래스) |
| [`Hand::get_lifecycle()`](07_cpp_api_reference/hand.md#handget_lifecycle) | 관측된 [`HandLifecycle`](07_cpp_api_reference/types_state.md#handlifecycle-열거형) |
| [`Hand::get_state()`](07_cpp_api_reference/hand.md#handget_state) | 최신 [`HandState`](07_cpp_api_reference/types_state.md#handstate-구조체)를 전달한 객체에 기록 |
| [`Hand::get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics) | 최신 [`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics-구조체)를 전달한 객체에 기록 |
| [`Hand::get_hand_info()`](07_cpp_api_reference/hand.md#handget_hand_info) | 로봇 핸드가 알려 준 [`HandInfo`](07_cpp_api_reference/types_description.md#handinfo-구조체) |
| [`Hand::get_description()`](07_cpp_api_reference/hand.md#handget_description) | 이 hand 모델의 [`HandDescription`](07_cpp_api_reference/types_description.md#handdescription-구조체) |

**[`hand/hand_kinematics.hpp`](07_cpp_api_reference/hand_kinematics.md)**

| 함수 | 역할 |
|---|---|
| [`fk_actuator_to_joint()`](07_cpp_api_reference/hand_kinematics.md#fk_actuator_to_joint-함수) | 액추에이터 엔코더 → 관절 각도 |
| [`ik_joint_to_actuator()`](07_cpp_api_reference/hand_kinematics.md#ik_joint_to_actuator-함수) | 능동 관절(active joint) 각도 → 액추에이터 엔코더 |

**[`types/description.hpp`](07_cpp_api_reference/types_description.md)**

| 함수 | 역할 |
|---|---|
| [`to_string(Finger)`](07_cpp_api_reference/types_description.md#finger-열거형) | 손가락 이름 |
| [`to_string(TactileArea)`](07_cpp_api_reference/types_description.md#tactilearea-열거형) | 촉각 영역 이름 |
| [`to_string(HandModel)`](07_cpp_api_reference/types_description.md#handmodel-열거형) | `HandModel` → 문자열 |
| [`parse_hand_model()`](07_cpp_api_reference/types_description.md#parse_hand_model-함수) | 문자열 → `HandModel` |
| [`get_description()`](07_cpp_api_reference/types_description.md#get_description-함수) | `HandModel` → `HandDescription` |

**[`types/config.hpp`](07_cpp_api_reference/types_config.md)**

| 함수 | 역할 |
|---|---|
| [`to_string(ConnectionMode)`](07_cpp_api_reference/types_config.md#connectionmode-열거형) | 연결 방식 이름 |
| [`to_string(SafetyPolicy)`](07_cpp_api_reference/types_config.md#safetypolicy-열거형) | 안전 정책 이름 |
| [`to_string(WorkspaceClamp)`](07_cpp_api_reference/types_config.md#workspaceclamp-열거형) | 동작 범위 투영 방식 이름 |
| [`HandConfig::HandConfig()`](07_cpp_api_reference/types_config.md#handconfighandconfig) | 필수 필드를 받고 나머지 필드를 기본값으로 설정한 config |
| [`JointImpedanceConfig::JointImpedanceConfig(HandDescription)`](07_cpp_api_reference/types_config.md#jointimpedanceconfigjointimpedanceconfig) | 모델 기본값으로 설정한 joint impedance 설정 |

**[`types/command.hpp`](07_cpp_api_reference/types_command.md)**

| 함수 | 역할 |
|---|---|
| [`to_string(CommandMode)`](07_cpp_api_reference/types_command.md#commandmode-열거형) | 명령 종류 이름 |
| [`JointPositionCommand::JointPositionCommand(HandDescription)`](07_cpp_api_reference/types_command.md#jointpositioncommandjointpositioncommand) | `target`이 능동 관절 수만큼의 `0`인 명령 |
| [`JointPositionCommand::clamp(HandDescription, WorkspaceClamp)`](07_cpp_api_reference/types_command.md#jointpositioncommandclamp) | target을 동작 범위 안으로 투영 |
| [`JointImpedanceCommand::JointImpedanceCommand(HandDescription)`](07_cpp_api_reference/types_command.md#jointimpedancecommandjointimpedancecommand) | `target`이 능동 관절 수만큼의 `0`인 명령 |
| [`JointImpedanceCommand::clamp(HandDescription, WorkspaceClamp)`](07_cpp_api_reference/types_command.md#jointimpedancecommandclamp) | target을 동작 범위 안으로 투영 |
| [`ActuatorPositionCommand::ActuatorPositionCommand(HandDescription)`](07_cpp_api_reference/types_command.md#actuatorpositioncommandactuatorpositioncommand) | `target`이 액추에이터 수만큼의 `0`인 명령 |
| [`ActuatorEffortCommand::ActuatorEffortCommand(HandDescription)`](07_cpp_api_reference/types_command.md#actuatoreffortcommandactuatoreffortcommand) | `target`이 액추에이터 수만큼의 `0`인 명령 |

**[`types/state.hpp`](07_cpp_api_reference/types_state.md)**

| 함수 | 역할 |
|---|---|
| [`to_string(HandLifecycle)`](07_cpp_api_reference/types_state.md#handlifecycle-열거형) | lifecycle 이름 |
| [`to_string(HomingState)`](07_cpp_api_reference/types_state.md#homingstate-열거형) | 호밍 상태 이름 |
| [`to_string(SetpointMode)`](07_cpp_api_reference/types_state.md#setpointmode-열거형) | 액추에이터에 송신한 값의 종류 이름 |
| [`to_string(CommandSource)`](07_cpp_api_reference/types_state.md#commandsource-열거형) | 제어 주체 이름 |
| [`HandState::HandState(HandDescription)`](07_cpp_api_reference/types_state.md#handstatehandstate) | 모델의 길이로 배열을 만든 `HandState` |
| [`TactileState::operator[]`](07_cpp_api_reference/types_state.md#tactilestate-클래스) | 촉각 영역 하나의 [`Taxels`](07_cpp_api_reference/types_state.md#taxels-클래스) |
| [`Taxels::operator[]`](07_cpp_api_reference/types_state.md#taxels-클래스) | 영역 안 taxel 하나의 값 |

**[`types/diagnostics.hpp`](07_cpp_api_reference/types_diagnostics.md)**

| 함수 | 역할 |
|---|---|
| [`to_string(Alert)`](07_cpp_api_reference/types_diagnostics.md#alert-열거형) | 알림 수준 이름 |
| [`to_string(ActuatorErrorCode)`](07_cpp_api_reference/types_diagnostics.md#actuatorerrorcode-열거형) | 액추에이터 error code 이름 |
| [`to_string(ActuatorIssue)`](07_cpp_api_reference/types_diagnostics.md#actuatorissue-열거형) | SDK가 기록한 문제 이름 |
| [`Diagnostics::Diagnostics(HandDescription)`](07_cpp_api_reference/types_diagnostics.md#diagnosticsdiagnostics) | 모델의 길이로 배열을 만든 `Diagnostics` |

**[`types/error.hpp`](07_cpp_api_reference/types_error.md)**

| 함수 | 역할 |
|---|---|
| [`Exception::Exception()`](07_cpp_api_reference/types_error.md#exceptionexception) | 로봇 핸드·error code와 message로 예외 생성 |
| [`Exception::code()`](07_cpp_api_reference/types_error.md#exceptioncode) | error code 반환 |
| [`can_reconnect()`](07_cpp_api_reference/types_error.md#can_reconnect-함수) | error code나 예외가 다시 시도해 복구할 수 있는 실패인지 |

**[`logging/logging.hpp`](07_cpp_api_reference/logging.md)**

| 함수 | 역할 |
|---|---|
| [`set_log_level()`](07_cpp_api_reference/logging.md#set_log_level-함수) | 콘솔 sink의 최소 level |
| [`set_log_to_console()`](07_cpp_api_reference/logging.md#set_log_to_console-함수) | 콘솔 sink on/off |
| [`set_log_to_file()`](07_cpp_api_reference/logging.md#set_log_to_file-함수) | 파일 sink on/off |
| [`set_log_directory()`](07_cpp_api_reference/logging.md#set_log_directory-함수) | log 파일을 쓰는 폴더 |
| [`flush_log()`](07_cpp_api_reference/logging.md#flush_log-함수) | 남은 log 기록 |
| [`set_log_callback()`](07_cpp_api_reference/logging.md#set_log_callback-함수) | 애플리케이션 logger로 중계 |

## 2. 타입 목록

열거형·구조체·클래스·별칭 전부입니다. 선언된 파일별로 묶었습니다.

**[`hand/hand_manager.hpp`](07_cpp_api_reference/hand_manager.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| [`HandManager`](07_cpp_api_reference/hand_manager.md#handmanager-클래스) | 클래스 | hand 자원을 만들고 소유하는 move-only 타입 |

**[`hand/hand.hpp`](07_cpp_api_reference/hand.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| [`Hand`](07_cpp_api_reference/hand.md#hand-클래스) | 클래스 | 연결·제어·조회를 하는 핸들 |

**[`types/description.hpp`](07_cpp_api_reference/types_description.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| [`HandSide`](07_cpp_api_reference/types_description.md#handside-열거형) | 열거형 | 왼손 / 오른손 |
| [`Finger`](07_cpp_api_reference/types_description.md#finger-열거형) | 열거형 | 손가락 종류 |
| [`TactileArea`](07_cpp_api_reference/types_description.md#tactilearea-열거형) | 열거형 | 촉각 영역 종류 |
| [`HandModel`](07_cpp_api_reference/types_description.md#handmodel-열거형) | 열거형 | 로봇 핸드 모델 |
| [`HandDescription`](07_cpp_api_reference/types_description.md#handdescription-구조체) | 구조체 | 모델의 배열 길이·순서·이름 |
| [`HandInfo`](07_cpp_api_reference/types_description.md#handinfo-구조체) | 구조체 | 로봇 핸드가 알려 준 정보 |

**[`types/config.hpp`](07_cpp_api_reference/types_config.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| [`ConnectionMode`](07_cpp_api_reference/types_config.md#connectionmode-열거형) | 열거형 | SDK가 받는 데이터 |
| [`SafetyPolicy`](07_cpp_api_reference/types_config.md#safetypolicy-열거형) | 열거형 | 액추에이터 오류와 촉각 데이터 수신 끊김에 적용하는 안전 정책 |
| [`WorkspaceClamp`](07_cpp_api_reference/types_config.md#workspaceclamp-열거형) | 열거형 | 동작 범위 밖 관절 명령을 범위 안으로 옮기는 방식 |
| [`HandConfig`](07_cpp_api_reference/types_config.md#handconfig-구조체) | 구조체 | [`HandManager::create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate)에 전달하는 설정 |
| [`JointPositionConfig`](07_cpp_api_reference/types_config.md#jointpositionconfig-구조체) | 구조체 | joint position controller의 필터 설정 |
| [`JointImpedanceConfig`](07_cpp_api_reference/types_config.md#jointimpedanceconfig-구조체) | 구조체 | joint impedance controller의 gain 설정 |

**[`types/command.hpp`](07_cpp_api_reference/types_command.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| [`CommandMode`](07_cpp_api_reference/types_command.md#commandmode-열거형) | 열거형 | 활성 controller |
| [`Idle`](07_cpp_api_reference/types_command.md#idle-구조체) | 구조체 | 모든 액추에이터의 effort를 `0`으로 |
| [`JointPositionCommand`](07_cpp_api_reference/types_command.md#jointpositioncommand-구조체) | 구조체 | 관절 위치 목표 |
| [`JointImpedanceCommand`](07_cpp_api_reference/types_command.md#jointimpedancecommand-구조체) | 구조체 | joint impedance 목표 |
| [`ActuatorPositionCommand`](07_cpp_api_reference/types_command.md#actuatorpositioncommand-구조체) | 구조체 | 액추에이터 위치 목표 |
| [`ActuatorEffortCommand`](07_cpp_api_reference/types_command.md#actuatoreffortcommand-구조체) | 구조체 | 액추에이터 effort 목표 |

**[`types/state.hpp`](07_cpp_api_reference/types_state.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| [`HandLifecycle`](07_cpp_api_reference/types_state.md#handlifecycle-열거형) | 열거형 | `Hand`의 상태 4개 |
| [`HomingState`](07_cpp_api_reference/types_state.md#homingstate-열거형) | 열거형 | 원점 상태 |
| [`SetpointMode`](07_cpp_api_reference/types_state.md#setpointmode-열거형) | 열거형 | 액추에이터에 송신한 값의 종류 |
| [`CommandSource`](07_cpp_api_reference/types_state.md#commandsource-열거형) | 열거형 | 이번 주기의 제어 주체 |
| [`HandState`](07_cpp_api_reference/types_state.md#handstate-구조체) | 구조체 | [`Hand::get_state()`](07_cpp_api_reference/hand.md#handget_state) 함수로 읽는 값 |
| [`ActuatorState`](07_cpp_api_reference/types_state.md#actuatorstate-구조체) | 구조체 | 액추에이터마다 위치·속도·전류 |
| [`JointState`](07_cpp_api_reference/types_state.md#jointstate-구조체) | 구조체 | 관절마다 각도·속도·추정 토크 |
| [`TactileState`](07_cpp_api_reference/types_state.md#tactilestate-클래스) | 클래스 | 촉각 센서의 raw 값 |
| [`Taxels`](07_cpp_api_reference/types_state.md#taxels-클래스) | 클래스 | 촉각 영역 하나의 값을 읽는 view |
| [`CommandedState`](07_cpp_api_reference/types_state.md#commandedstate-구조체) | 구조체 | 이번 주기의 명령과 액추에이터에 송신한 값 |

**[`types/diagnostics.hpp`](07_cpp_api_reference/types_diagnostics.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| [`Alert`](07_cpp_api_reference/types_diagnostics.md#alert-열거형) | 열거형 | 진단 결과의 알림 수준 |
| [`ActuatorErrorCode`](07_cpp_api_reference/types_diagnostics.md#actuatorerrorcode-열거형) | 열거형 | 액추에이터가 보고한 error code |
| [`ActuatorIssue`](07_cpp_api_reference/types_diagnostics.md#actuatorissue-열거형) | 열거형 | SDK가 액추에이터에 대해 기록한 문제 |
| [`ActuatorHealth`](07_cpp_api_reference/types_diagnostics.md#actuatorhealth-구조체) | 구조체 | 액추에이터 하나의 enable·issue·error code |
| [`LoopHealth`](07_cpp_api_reference/types_diagnostics.md#loophealth-구조체) | 구조체 | 제어·통신 루프의 주기와 처리 시간 |
| [`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics-구조체) | 구조체 | [`Hand::get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics) 함수로 읽는 값 |

**[`types/error.hpp`](07_cpp_api_reference/types_error.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| [`Exception`](07_cpp_api_reference/types_error.md#exception-클래스) | 클래스 | 실패한 public 호출이 던지는 예외 |
| [`error_code`](07_cpp_api_reference/types_error.md#error_code-네임스페이스) | 네임스페이스 | error code 상수 |

**[`logging/logging.hpp`](07_cpp_api_reference/logging.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| [`LogLevel`](07_cpp_api_reference/logging.md#loglevel-열거형) | 열거형 | log level |
| [`LogRecord`](07_cpp_api_reference/logging.md#logrecord-구조체) | 구조체 | 콜백이 받는 log 한 줄 |
| [`LogCallback`](07_cpp_api_reference/logging.md#set_log_callback-함수) | 별칭 | 콜백 형태 |

**[`version.hpp`](07_cpp_api_reference/version.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| 버전 상수 | `constexpr` | `kVersionMajor`·`kVersionMinor`·`kVersionPatch`·`kVersionString` |
