[← AIDIN Hand Gen2 SDK](../../README.ko.md) | [English](../en/07_cpp_api_reference.md) | 한국어

# C++ API 레퍼런스

public 심볼을 헤더 파일별로 정리했습니다. 함수 항목은 선언과 계약을, 구조체 항목은 필드 표를
포함합니다. 사용 순서와 배경은 [6. C++ 사용 가이드](06_cpp_usage_guide.md), error code별 조치는
[13. 오류 메시지와 조치](13_error_messages.md)에 있습니다.

모든 public 심볼은 다음 헤더 하나로 include합니다. API 레퍼런스의 예제는 `ah2`를 alias로 사용합니다.

```cpp
#include <aidin_hand2/aidin_hand2.hpp>   // 모든 public 심볼, aidin_hand2 네임스페이스
namespace ah2 = aidin_hand2;             // 예제의 alias
```

## 목차

&nbsp;&nbsp;[**1. 함수 목록**](#1-함수-목록)<br>
&nbsp;&nbsp;[**2. 타입 목록**](#2-타입-목록)

헤더 파일별 문서는 다음과 같습니다.

&nbsp;&nbsp;[**`hand/hand_manager.hpp`**](07_cpp_api_reference/hand_manager.md): `HandManager`<br>
&nbsp;&nbsp;[**`hand/hand.hpp`**](07_cpp_api_reference/hand.md): `Hand`<br>
&nbsp;&nbsp;[**`hand/hand_kinematics.hpp`**](07_cpp_api_reference/hand_kinematics.md): kinematics 함수<br>
&nbsp;&nbsp;[**`types/description.hpp`**](07_cpp_api_reference/types_description.md): `HandModel`, `HandDescription`, `HandInfo`, 배열 규약<br>
&nbsp;&nbsp;[**`types/config.hpp`**](07_cpp_api_reference/types_config.md): `HandConfig`, controller 설정<br>
&nbsp;&nbsp;[**`types/command.hpp`**](07_cpp_api_reference/types_command.md): `CommandMode`, 명령 구조체 5개<br>
&nbsp;&nbsp;[**`types/state.hpp`**](07_cpp_api_reference/types_state.md): `HandLifecycle`, `HandState`<br>
&nbsp;&nbsp;[**`types/diagnostics.hpp`**](07_cpp_api_reference/types_diagnostics.md): `Diagnostics`<br>
&nbsp;&nbsp;[**`types/error.hpp`**](07_cpp_api_reference/types_error.md): `Exception`, error code 상수<br>
&nbsp;&nbsp;[**`logging/logging.hpp`**](07_cpp_api_reference/logging.md): log 설정 함수<br>
&nbsp;&nbsp;[**`version.hpp`**](07_cpp_api_reference/version.md): 버전 상수

---

## 1. 함수 목록

public 함수 전부입니다. 선언된 파일별로 묶었습니다.

**[`hand/hand_manager.hpp`](07_cpp_api_reference/hand_manager.md)**

| 함수 | 역할 |
|---|---|
| [`HandManager::HandManager()`](07_cpp_api_reference/hand_manager.md#handmanagerhandmanager) | 빈 `HandManager` 객체 생성<br>다른 `HandManager` 객체에서 이동 |
| [`HandManager::~HandManager()`](07_cpp_api_reference/hand_manager.md#handmanagerhandmanager-1) | 소유한 `HandCore` 객체를 모두 파기 |
| [`HandManager::operator=`](07_cpp_api_reference/hand_manager.md#handmanageroperator) | 이동 대입 |
| [`HandManager::create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate) | `HandCore` 객체를 생성하고 `Hand` 객체 반환 |
| [`HandManager::destroy()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy) | `Hand` 객체가 가리키는 `HandCore` 객체 하나를 파기 |
| [`HandManager::destroy_all()`](07_cpp_api_reference/hand_manager.md#handmanagerdestroy_all) | 소유한 `HandCore` 객체를 모두 파기 |

**[`hand/hand.hpp`](07_cpp_api_reference/hand.md)**

| 함수 | 역할 |
|---|---|
| [`Hand::connect()`](07_cpp_api_reference/hand.md#handconnect) | CAN에 연결하고 데이터 수신 시작 |
| [`Hand::disconnect()`](07_cpp_api_reference/hand.md#handdisconnect) | `Running` 상태이면 stop 확인 후 연결 해제 |
| [`Hand::run()`](07_cpp_api_reference/hand.md#handrun) | 액추에이터 enable을 확인하고 제어 시작 |
| [`Hand::stop()`](07_cpp_api_reference/hand.md#handstop) | 액추에이터 stop을 확인하고 `Connected` 상태로 전환 |
| [`Hand::home()`](07_cpp_api_reference/hand.md#handhome) | 호밍 실행, 완료까지 대기(blocking) |
| [`Hand::clear_fault()`](07_cpp_api_reference/hand.md#handclear_fault) | 액추에이터 오류를 해제하고 `Connected` 상태로 전환 |
| [`Hand::set_command()`](07_cpp_api_reference/hand.md#handset_command) | 명령 구조체 5개 중 하나를 전달하고 controller 선택 |
| [`Hand::get_command_mode()`](07_cpp_api_reference/hand.md#handget_command_mode) | 마지막으로 설정된 명령의 [`CommandMode`](07_cpp_api_reference/types_command.md#commandmode-열거형) 값 |
| [`Hand::set_max_effort()`](07_cpp_api_reference/hand.md#handset_max_effort) | 공통 또는 액추에이터별 max effort 설정 |
| [`Hand::get_max_effort()`](07_cpp_api_reference/hand.md#handget_max_effort) | 적용 중인 액추에이터별 max effort |
| [`Hand::set_controller_config()`](07_cpp_api_reference/hand.md#handset_controller_config) | joint position controller나 joint impedance controller의 설정 |
| [`Hand::get_joint_position_config()`](07_cpp_api_reference/hand.md#handget_joint_position_config) | 적용 중인 joint position controller 설정 |
| [`Hand::get_joint_impedance_config()`](07_cpp_api_reference/hand.md#handget_joint_impedance_config) | 적용 중인 joint impedance controller 설정 |
| [`Hand::set_workspace_clamp()`](07_cpp_api_reference/hand.md#handset_workspace_clamp) | 동작 범위 clamp 방식 설정 |
| [`Hand::get_workspace_clamp()`](07_cpp_api_reference/hand.md#handget_workspace_clamp) | 적용 중인 동작 범위 clamp 방식 |
| [`Hand::set_tactile_bias()`](07_cpp_api_reference/hand.md#handset_tactile_bias) | 다음 주기의 촉각 raw 값을 bias로 설정 |
| [`Hand::reset_tactile_bias()`](07_cpp_api_reference/hand.md#handreset_tactile_bias) | 촉각 bias를 `0`으로 초기화 |
| [`Hand::get_tactile_bias()`](07_cpp_api_reference/hand.md#handget_tactile_bias) | 설정된 촉각 bias([`TactileState`](07_cpp_api_reference/types_state.md#tactilestate-클래스)) |
| [`Hand::get_lifecycle()`](07_cpp_api_reference/hand.md#handget_lifecycle) | 현재 lifecycle([`HandLifecycle`](07_cpp_api_reference/types_state.md#handlifecycle-열거형)) |
| [`Hand::get_state()`](07_cpp_api_reference/hand.md#handget_state) | 최신 [`HandState`](07_cpp_api_reference/types_state.md#handstate-구조체) 값 읽기 |
| [`Hand::get_diagnostics()`](07_cpp_api_reference/hand.md#handget_diagnostics) | 최신 [`Diagnostics`](07_cpp_api_reference/types_diagnostics.md#diagnostics-구조체) 값 읽기 |
| [`Hand::get_hand_info()`](07_cpp_api_reference/hand.md#handget_hand_info) | 연결할 때 로봇 핸드가 보고한 [`HandInfo`](07_cpp_api_reference/types_description.md#handinfo-구조체) |
| [`Hand::get_description()`](07_cpp_api_reference/hand.md#handget_description) | `hand_model` 필드에 지정한 로봇 핸드 모델의 [`HandDescription`](07_cpp_api_reference/types_description.md#handdescription-구조체) |

**[`hand/hand_kinematics.hpp`](07_cpp_api_reference/hand_kinematics.md)**

| 함수 | 역할 |
|---|---|
| [`fk_actuator_to_joint()`](07_cpp_api_reference/hand_kinematics.md#fk_actuator_to_joint-함수) | 엔코더 카운트 → 관절 각도 |
| [`ik_joint_to_actuator()`](07_cpp_api_reference/hand_kinematics.md#ik_joint_to_actuator-함수) | 능동 관절(active joint) 각도 → 엔코더 카운트 |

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
| [`to_string(ConnectionMode)`](07_cpp_api_reference/types_config.md#connectionmode-열거형) | 연결 모드 이름 |
| [`to_string(SafetyPolicy)`](07_cpp_api_reference/types_config.md#safetypolicy-열거형) | 안전 정책 이름 |
| [`to_string(WorkspaceClamp)`](07_cpp_api_reference/types_config.md#workspaceclamp-열거형) | 동작 범위 투영 방식 이름 |
| [`HandConfig::HandConfig()`](07_cpp_api_reference/types_config.md#handconfighandconfig) | 필수 필드 3개는 인자로 지정, 나머지 필드는 기본값 |
| [`JointImpedanceConfig::JointImpedanceConfig(HandDescription)`](07_cpp_api_reference/types_config.md#jointimpedanceconfigjointimpedanceconfig) | 모든 필드를 기본값으로 초기화한 `JointImpedanceConfig` 객체 |

**[`types/command.hpp`](07_cpp_api_reference/types_command.md)**

| 함수 | 역할 |
|---|---|
| [`to_string(CommandMode)`](07_cpp_api_reference/types_command.md#commandmode-열거형) | 명령 종류 이름 |
| [`JointPositionCommand::JointPositionCommand(HandDescription)`](07_cpp_api_reference/types_command.md#jointpositioncommandjointpositioncommand) | `target` 필드를 길이 `active_joint_count`, 모두 `0`으로 초기화한 명령 |
| [`JointPositionCommand::clamp(HandDescription, WorkspaceClamp)`](07_cpp_api_reference/types_command.md#jointpositioncommandclamp) | `target` 필드를 동작 범위 안으로 투영 |
| [`JointImpedanceCommand::JointImpedanceCommand(HandDescription)`](07_cpp_api_reference/types_command.md#jointimpedancecommandjointimpedancecommand) | `target` 필드를 길이 `active_joint_count`, 모두 `0`으로 초기화한 명령 |
| [`JointImpedanceCommand::clamp(HandDescription, WorkspaceClamp)`](07_cpp_api_reference/types_command.md#jointimpedancecommandclamp) | `target` 필드를 동작 범위 안으로 투영 |
| [`ActuatorPositionCommand::ActuatorPositionCommand(HandDescription)`](07_cpp_api_reference/types_command.md#actuatorpositioncommandactuatorpositioncommand) | `target` 필드를 길이 `actuator_count`, 모두 `0`으로 초기화한 명령 |
| [`ActuatorEffortCommand::ActuatorEffortCommand(HandDescription)`](07_cpp_api_reference/types_command.md#actuatoreffortcommandactuatoreffortcommand) | `target` 필드를 길이 `actuator_count`, 모두 `0`으로 초기화한 명령 |

**[`types/state.hpp`](07_cpp_api_reference/types_state.md)**

| 함수 | 역할 |
|---|---|
| [`to_string(HandLifecycle)`](07_cpp_api_reference/types_state.md#handlifecycle-열거형) | lifecycle 이름 |
| [`to_string(HomingState)`](07_cpp_api_reference/types_state.md#homingstate-열거형) | 호밍 상태 이름 |
| [`to_string(SetpointMode)`](07_cpp_api_reference/types_state.md#setpointmode-열거형) | 액추에이터에 송신한 값의 종류 이름 |
| [`to_string(CommandSource)`](07_cpp_api_reference/types_state.md#commandsource-열거형) | 제어 주체 이름 |
| [`HandState::HandState(HandDescription)`](07_cpp_api_reference/types_state.md#handstatehandstate) | 모든 배열의 길이를 `HandDescription` 구조체의 개수 필드 값으로 초기화한 `HandState` 객체 |
| [`TactileState::TactileState(HandDescription)`](07_cpp_api_reference/types_state.md#tactilestate-클래스) | `HandDescription` 구조체의 `taxel_count` 필드 값만큼의 `0`으로 초기화한 `TactileState` 객체 |
| [`TactileState::operator[]`](07_cpp_api_reference/types_state.md#tactilestate-클래스) | 촉각 영역 하나의 [`Taxels`](07_cpp_api_reference/types_state.md#taxels-클래스) |
| [`Taxels::operator[]`](07_cpp_api_reference/types_state.md#taxels-클래스) | 영역 안 taxel 하나의 값 |

**[`types/diagnostics.hpp`](07_cpp_api_reference/types_diagnostics.md)**

| 함수 | 역할 |
|---|---|
| [`to_string(Alert)`](07_cpp_api_reference/types_diagnostics.md#alert-열거형) | 알림 수준 이름 |
| [`to_string(ActuatorErrorCode)`](07_cpp_api_reference/types_diagnostics.md#actuatorerrorcode-열거형) | 액추에이터 error code 이름 |
| [`to_string(ActuatorIssue)`](07_cpp_api_reference/types_diagnostics.md#actuatorissue-열거형) | SDK가 기록한 문제 이름 |
| [`to_string(CommsStatus)`](07_cpp_api_reference/types_diagnostics.md#commsstatus-열거형) | 통신 상태 이름 |
| [`Diagnostics::Diagnostics(HandDescription)`](07_cpp_api_reference/types_diagnostics.md#diagnosticsdiagnostics) | 모든 배열의 길이를 `HandDescription` 구조체의 개수 필드 값으로 초기화한 `Diagnostics` 객체 |

**[`types/error.hpp`](07_cpp_api_reference/types_error.md)**

| 함수 | 역할 |
|---|---|
| [`Exception::Exception()`](07_cpp_api_reference/types_error.md#exceptionexception) | error code와 메시지로 예외 생성<br>`HandSide` 값을 함께 지정하는 생성자 포함 |
| [`Exception::code()`](07_cpp_api_reference/types_error.md#exceptioncode) | error code 반환 |
| [`can_reconnect()`](07_cpp_api_reference/types_error.md#can_reconnect-함수) | error code나 예외가 다시 시도해 복구할 수 있는 실패인지 |

**[`logging/logging.hpp`](07_cpp_api_reference/logging.md)**

| 함수 | 역할 |
|---|---|
| [`set_log_level()`](07_cpp_api_reference/logging.md#set_log_level-함수) | 콘솔 sink의 최소 level |
| [`set_log_to_console()`](07_cpp_api_reference/logging.md#set_log_to_console-함수) | 콘솔 sink 사용 여부 |
| [`set_log_to_file()`](07_cpp_api_reference/logging.md#set_log_to_file-함수) | 파일 sink 사용 여부 |
| [`set_log_directory()`](07_cpp_api_reference/logging.md#set_log_directory-함수) | log 파일을 기록할 폴더 |
| [`flush_log()`](07_cpp_api_reference/logging.md#flush_log-함수) | 남은 log 기록 |
| [`set_log_callback()`](07_cpp_api_reference/logging.md#set_log_callback-함수) | log를 출력할 애플리케이션의 콜백 |

## 2. 타입 목록

public 열거형·구조체·클래스·네임스페이스·별칭·상수 전부입니다. 선언된 파일별로 묶었습니다.

**[`hand/hand_manager.hpp`](07_cpp_api_reference/hand_manager.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| [`HandManager`](07_cpp_api_reference/hand_manager.md#handmanager-클래스) | 클래스 | `HandCore` 객체를 생성하고 파기하는 factory |

**[`hand/hand.hpp`](07_cpp_api_reference/hand.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| [`Hand`](07_cpp_api_reference/hand.md#hand-클래스) | 클래스 | `HandCore` 객체 하나를 가리키는 핸들 |

**[`types/description.hpp`](07_cpp_api_reference/types_description.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| [`HandSide`](07_cpp_api_reference/types_description.md#handside-열거형) | 열거형 | 왼손 / 오른손 |
| [`Finger`](07_cpp_api_reference/types_description.md#finger-열거형) | 열거형 | 손가락 종류 |
| [`TactileArea`](07_cpp_api_reference/types_description.md#tactilearea-열거형) | 열거형 | 촉각 영역 종류 |
| [`HandModel`](07_cpp_api_reference/types_description.md#handmodel-열거형) | 열거형 | 로봇 핸드 모델 |
| [`HandDescription`](07_cpp_api_reference/types_description.md#handdescription-구조체) | 구조체 | 모델의 배열 길이·순서·이름 |
| [`HandInfo`](07_cpp_api_reference/types_description.md#handinfo-구조체) | 구조체 | 연결할 때 로봇 핸드가 보고한 정보 |

**[`types/config.hpp`](07_cpp_api_reference/types_config.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| [`ConnectionMode`](07_cpp_api_reference/types_config.md#connectionmode-열거형) | 열거형 | 로봇 핸드 연결 모드 |
| [`SafetyPolicy`](07_cpp_api_reference/types_config.md#safetypolicy-열거형) | 열거형 | 액추에이터 오류와 촉각 데이터 수신 끊김에 적용하는 안전 정책 |
| [`WorkspaceClamp`](07_cpp_api_reference/types_config.md#workspaceclamp-열거형) | 열거형 | 동작 범위 clamp 방식 |
| [`HandConfig`](07_cpp_api_reference/types_config.md#handconfig-구조체) | 구조체 | [`HandManager::create()`](07_cpp_api_reference/hand_manager.md#handmanagercreate) 함수에 전달하는 설정 |
| [`JointPositionConfig`](07_cpp_api_reference/types_config.md#jointpositionconfig-구조체) | 구조체 | joint position controller의 저역 통과 필터와 deadband 설정 |
| [`JointImpedanceConfig`](07_cpp_api_reference/types_config.md#jointimpedanceconfig-구조체) | 구조체 | joint impedance controller의 강성과 저역 통과 필터 설정 |

**[`types/command.hpp`](07_cpp_api_reference/types_command.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| [`CommandMode`](07_cpp_api_reference/types_command.md#commandmode-열거형) | 열거형 | 명령 구조체의 종류 |
| [`Idle`](07_cpp_api_reference/types_command.md#idle-구조체) | 구조체 | 모든 액추에이터에 effort `0`을 송신하는 명령 |
| [`JointPositionCommand`](07_cpp_api_reference/types_command.md#jointpositioncommand-구조체) | 구조체 | joint position controller가 처리하는 관절 각도 명령 |
| [`JointImpedanceCommand`](07_cpp_api_reference/types_command.md#jointimpedancecommand-구조체) | 구조체 | joint impedance controller가 처리하는 관절 각도 명령 |
| [`ActuatorPositionCommand`](07_cpp_api_reference/types_command.md#actuatorpositioncommand-구조체) | 구조체 | 액추에이터 위치 명령 |
| [`ActuatorEffortCommand`](07_cpp_api_reference/types_command.md#actuatoreffortcommand-구조체) | 구조체 | 액추에이터 effort 명령 |

**[`types/state.hpp`](07_cpp_api_reference/types_state.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| [`HandLifecycle`](07_cpp_api_reference/types_state.md#handlifecycle-열거형) | 열거형 | `Hand` 클래스의 lifecycle 값 4개 |
| [`HomingState`](07_cpp_api_reference/types_state.md#homingstate-열거형) | 열거형 | 호밍 진행 상황 |
| [`SetpointMode`](07_cpp_api_reference/types_state.md#setpointmode-열거형) | 열거형 | 액추에이터에 송신한 값의 종류 |
| [`CommandSource`](07_cpp_api_reference/types_state.md#commandsource-열거형) | 열거형 | 이번 주기에 로봇 핸드를 제어하는 주체 |
| [`HandState`](07_cpp_api_reference/types_state.md#handstate-구조체) | 구조체 | [`Hand::get_state()`](07_cpp_api_reference/hand.md#handget_state) 함수로 읽는 값 |
| [`ActuatorState`](07_cpp_api_reference/types_state.md#actuatorstate-구조체) | 구조체 | 액추에이터마다 위치·속도·전류 |
| [`JointState`](07_cpp_api_reference/types_state.md#jointstate-구조체) | 구조체 | 관절마다 각도·속도·추정 토크 |
| [`TactileState`](07_cpp_api_reference/types_state.md#tactilestate-클래스) | 클래스 | 촉각 센서의 raw 값 |
| [`Taxels`](07_cpp_api_reference/types_state.md#taxels-클래스) | 클래스 | 촉각 영역 하나의 값을 읽는 view |
| [`CommandedState`](07_cpp_api_reference/types_state.md#commandedstate-구조체) | 구조체 | 이번 주기의 명령과 액추에이터에 송신한 값 |

**[`types/diagnostics.hpp`](07_cpp_api_reference/types_diagnostics.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| [`Alert`](07_cpp_api_reference/types_diagnostics.md#alert-열거형) | 열거형 | 알림 수준 |
| [`ActuatorErrorCode`](07_cpp_api_reference/types_diagnostics.md#actuatorerrorcode-열거형) | 열거형 | 액추에이터가 보고한 오류 |
| [`ActuatorIssue`](07_cpp_api_reference/types_diagnostics.md#actuatorissue-열거형) | 열거형 | SDK가 액추에이터별로 감지해 기록한 문제 |
| [`ActuatorHealth`](07_cpp_api_reference/types_diagnostics.md#actuatorhealth-구조체) | 구조체 | 액추에이터 하나의 enable 여부, 오류, 문제 |
| [`LoopHealth`](07_cpp_api_reference/types_diagnostics.md#loophealth-구조체) | 구조체 | 제어·통신 루프의 주기와 처리 시간 |
| [`CommsStatus`](07_cpp_api_reference/types_diagnostics.md#commsstatus-열거형) | 열거형 | 데이터 종류별 수신·송신 상태 |
| [`CommsHealth`](07_cpp_api_reference/types_diagnostics.md#commshealth-구조체) | 구조체 | 데이터 종류별 수신·송신 상태와 주기 |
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
| [`LogRecord`](07_cpp_api_reference/logging.md#logrecord-구조체) | 구조체 | 콜백에 전달되는 log 한 줄 |
| [`LogCallback`](07_cpp_api_reference/logging.md#set_log_callback-함수) | 별칭 | 콜백 함수의 타입 |

**[`version.hpp`](07_cpp_api_reference/version.md)**

| 타입 | 종류 | 역할 |
|---|---|---|
| [버전 상수](07_cpp_api_reference/version.md) | 상수 | `kVersionMajor`·`kVersionMinor`·`kVersionPatch`·`kVersionString` |
