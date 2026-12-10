[← C++ API Reference](../07_cpp_api_reference.md) | [English](../../en/07_cpp_api_reference/hand.md) | 한국어

# `hand/hand.hpp`

| 심볼 | 종류 | 설명 |
|---|---|---|
| [`Hand`](#hand-클래스) | 클래스 | `HandCore` 객체 하나를 가리키는 핸들 |

---

## `Hand` 클래스

`Hand` 객체는 [`HandManager::create()`](hand_manager.md#handmanagercreate) 함수가 반환하고, `Hand` 객체가 가리키는
`HandCore` 객체는 [`HandManager::destroy()`](hand_manager.md#handmanagerdestroy) 함수로 파기합니다. `Hand` 객체는 복사할 수
없고 이동만 할 수 있으며, `Hand` 클래스의 멤버 함수는 여러 스레드에서 호출할 수 있습니다.

함수가 실패하면 [`Exception`](types_error.md#exception-클래스) 클래스의 예외를 던집니다. `set_*()`·
[`reset_tactile_bias()`](#handreset_tactile_bias) 함수는 요청을 거부하면 `false`를 반환합니다. 상태 전이 함수별 호출 가능
상태는 [6.2.2 상태 전이 호출](../06_cpp_usage_guide.md#22-상태-전이-호출)에 있습니다.

| 그룹 | 멤버 | 설명 |
|---|---|---|
| 연결 | [`connect()`](#handconnect) | CAN에 연결하고 데이터 수신 시작 |
| | [`disconnect()`](#handdisconnect) | `Running` 상태이면 stop 확인 후 연결 해제 |
| 운전 | [`run()`](#handrun) | 액추에이터 enable을 확인하고 제어 시작 |
| | [`stop()`](#handstop) | 액추에이터 stop을 확인하고 `Connected` 상태로 전환 |
| | [`home()`](#handhome) | 호밍 실행, 완료까지 대기 |
| | [`clear_fault()`](#handclear_fault) | 액추에이터 오류를 해제하고 `Connected` 상태로 전환 |
| 명령 | [`set_command()`](#handset_command) | 명령을 전달하고 controller 선택 |
| | [`get_command_mode()`](#handget_command_mode) | 마지막으로 설정된 명령의 `CommandMode` 값 |
| 설정 | [`set_max_effort()`](#handset_max_effort) | max effort 설정 |
| | [`get_max_effort()`](#handget_max_effort) | 적용 중인 max effort |
| | [`set_controller_config()`](#handset_controller_config) | joint position controller나 joint impedance controller의 설정 |
| | [`get_joint_position_config()`](#handget_joint_position_config) | 적용 중인 joint position controller 설정 |
| | [`get_joint_impedance_config()`](#handget_joint_impedance_config) | 적용 중인 joint impedance controller 설정 |
| | [`set_workspace_clamp()`](#handset_workspace_clamp) | 동작 범위 clamp 방식 설정 |
| | [`get_workspace_clamp()`](#handget_workspace_clamp) | 적용 중인 동작 범위 clamp 방식 |
| 촉각 | [`set_tactile_bias()`](#handset_tactile_bias) | 다음 주기의 촉각 raw 값을 bias로 설정 |
| | [`reset_tactile_bias()`](#handreset_tactile_bias) | 촉각 bias를 `0`으로 초기화 |
| | [`get_tactile_bias()`](#handget_tactile_bias) | 설정된 촉각 bias |
| 조회 | [`get_lifecycle()`](#handget_lifecycle) | 현재 lifecycle |
| | [`get_state()`](#handget_state) | 액추에이터·관절·촉각 센서·명령의 최신 상태 |
| | [`get_diagnostics()`](#handget_diagnostics) | 로봇 핸드와 제어·통신 루프의 최신 상태 |
| | [`get_hand_info()`](#handget_hand_info) | 연결할 때 로봇 핸드가 보고한 정보 |
| | [`get_description()`](#handget_description) | 로봇 핸드 모델의 배열 길이·이름·순서 |

---

### `Hand::connect()`

```cpp
void connect();
```

CAN에 연결하고, [`connection_mode`](types_config.md#handconfig-구조체) 필드 값에 따른 로봇 핸드의 데이터를 모두 수신할
때까지 최대 10 s 기다립니다. `connect()` 함수는 액추에이터를 enable하지 않습니다. 기다리는 동안 다른 스레드가
`disconnect()` 함수를 호출하거나 `HandCore` 객체를 파기하면 `connect()` 함수는 예외 없이 반환하고, lifecycle은
`Disconnected` 상태입니다.

**Throws**         ｜ E111 · E201 · E207 · E3xx · E401 · E601<br>
**Preconditions**  ｜ `Disconnected` · `Connected`(즉시 반환)<br>
**Postconditions** ｜ `Connected`<br>
**Notes**          ｜ 애플리케이션이 시그널 핸들러를 설치하지 않았고 block하지도 않은 다음 표의 시그널에 SDK가 시그널 핸들러를
설치합니다. SDK의 시그널 핸들러는 `Running` 상태인 로봇 핸드에 stop을 송신하고 `stderr`에
`[aidin_hand2] stop sent before the signal acts` 줄을 출력한 뒤 시그널의 기본 동작을 실행합니다

| 시그널 | 기본 동작 |
|---|---|
| `SIGHUP` `SIGINT` `SIGQUIT` `SIGPIPE` `SIGTERM` `SIGABRT` `SIGBUS` `SIGFPE` `SIGILL` `SIGSEGV` | 프로그램 종료 |
| `SIGTSTP`(`Ctrl-Z`) `SIGTTIN` `SIGTTOU` | 프로그램 일시 정지<br>`SIGCONT`로 재개한 뒤: `Connected` 상태 |

---

### `Hand::disconnect()`

```cpp
void disconnect();
```

`Running` 상태이면 [`stop()`](#handstop) 함수와 같은 대상의 액추에이터 stop을 최대 1 s 동안 확인한 뒤 CAN 연결을
끊습니다. 직전 명령은 삭제되고 [`Idle`](types_command.md#idle-구조체)로 바뀝니다.

**Throws**         ｜ E207 · E307 · E402 · E505<br>
**Preconditions**  ｜ `Disconnected`(즉시 반환) · `Connected` · `Running` · `Faulted`<br>
**Postconditions** ｜ `Disconnected`<br>
**Notes**          ｜ stop을 확인하지 못해도 연결은 끊은 뒤 예외를 던집니다

---

### `Hand::run()`

```cpp
void run();
```

액추에이터를 enable하고 제어를 시작합니다. [`auto_home`](types_config.md#handconfig-구조체) 필드가 `true`이고
[`homing_state`](types_state.md#homingstate-열거형) 필드가 `Succeeded`가 아니면 [`home()`](#handhome) 함수와 같은 호밍을
먼저 실행합니다.

- 성공: [`disabled_actuators`](types_config.md#handconfig-구조체) 필드에 지정한 액추에이터와 오류를 보고한 액추에이터를 뺀
  나머지 액추에이터가 최대 4 s 안에 모두 enable되면 성공합니다. 첫 명령을 전달하기 전까지 로봇 핸드는 enable한 순간의
  측정 위치를 유지합니다.
- 시작 검사: 다음 경우에는 상태를 변경하지 않고 바로 예외를 던집니다.
  - `tactile_safety_policy` 필드 값이 `Safe`·`StrictSafe`이고 촉각 데이터의 `receive_status` 필드 값이 `Lost`인 경우
  - `actuator_health` 필드의 `issue` 필드 값이 `NoResponse`인 액추에이터가 있는 경우
  - `actuator_safety_policy` 필드 값이 허용하지 않는 액추에이터 오류가 있는 경우
- 실패: lifecycle은 `Connected`, 명령은 `Idle`입니다. stop을 확인하지 못하면 `Faulted` 상태로 전환됩니다.
- 중단: 기다리는 동안 다른 스레드가 `stop()`·`disconnect()` 함수를 호출하거나 `HandCore` 객체를 파기하면 stop을 확인한 뒤
  예외 없이 반환합니다. 반환한 뒤의 lifecycle은 `stop()` 함수 호출이면 `Connected`, `disconnect()` 함수 호출과 파기이면
  `Disconnected` 상태입니다. stop을 확인하지 못하면 `Faulted` 상태로 전환되고 예외를 던집니다.

**Throws**         ｜ E104 · E202 · E207 · E307 · E402 · E403 · E501 · E502 · E503 · E504(`auto_home`이 `true`일 때) · E505<br>
**Preconditions**  ｜ `Connected` · `Running`(즉시 반환)<br>
**Postconditions** ｜ `Running`

---

### `Hand::stop()`

```cpp
void stop();
```

액추에이터에 stop을 송신하고, [`disabled_actuators`](types_config.md#handconfig-구조체) 필드에 지정한 액추에이터와 오류를
보고한 액추에이터를 뺀 나머지 액추에이터의 stop을 확인한 뒤 `Connected` 상태로 전환합니다. 직전 명령은 삭제되고
[`Idle`](types_command.md#idle-구조체)로 바뀝니다.

**Throws**         ｜ E202 · E207 · E307 · E402 · E505<br>
**Preconditions**  ｜ `Connected`(즉시 반환) · `Running`<br>
**Postconditions** ｜ `Connected`<br>
**Notes**          ｜ 1 s 안에 stop을 확인하지 못하면 `Faulted` 상태로 전환되고, 액추에이터가 마지막 명령을 유지할 수
있습니다

---

### `Hand::home()`

```cpp
void home();
```

호밍을 실행하고 완료될 때까지 최대 22 s 기다립니다(blocking).

- 시작 검사: [`run()`](#handrun) 함수와 같습니다.
- 성공: 모든 액추에이터가 엔코더 카운트 `1000`을 유지합니다.
- 실패: `homing_state` 필드 값은 `Failed`, 명령은 `Idle`, lifecycle은 `Connected`입니다.
- 중단: `run()` 함수와 같습니다. `homing_state` 필드 값은 `Succeeded`가 아닙니다.

**Throws**         ｜ E104 · E202 · E207 · E307 · E402 · E403 · E501 · E502 · E504 · E505<br>
**Preconditions**  ｜ `Connected` · `Running`<br>
**Postconditions** ｜ `Running`, `homing_state` 필드 값 `Succeeded`<br>
**Notes**          ｜ 손가락이 hard stop까지 움직입니다. 주의 사항과 단계별 시간은 [6.3 호밍](../06_cpp_usage_guide.md#3-호밍)에
있습니다

---

### `Hand::clear_fault()`

```cpp
void clear_fault();
```

액추에이터 오류를 해제하고 `Connected` 상태로 전환합니다.

- `Faulted` 상태에서 호출: 재연결(최대 10 s) → 연결 안정 대기(최대 2 s) → 액추에이터 오류 해제(최대 1 s) →
  `Connected`. `homing_state` 필드 값은 `NotRun`, 명령은 `Idle`이 됩니다.
- `Connected` 상태에서 호출: 연결 안정 대기(연결 직후에만, 최대 2 s) → 액추에이터 오류 해제(최대 1 s). 연결은 유지되고
  `homing_state` 필드 값은 바뀌지 않습니다.
- 실패: 호출 전 lifecycle이 유지됩니다. `Faulted` 상태에서 호출했으면 실패의 error code가 새 `error_code` 필드 값이 됩니다.
- 중단: 기다리는 동안 다른 스레드가 `stop()`·`disconnect()` 함수를 호출하거나 `HandCore` 객체를 파기하면 예외 없이
  반환합니다. 반환한 뒤의 lifecycle은 `stop()` 함수 호출이면 호출 전 lifecycle, `disconnect()` 함수 호출과 파기이면
  `Disconnected` 상태입니다. `Faulted` 상태에서 호출했으면 `error_code` 필드 값은 바뀌지 않습니다.

**Throws**         ｜ E111 · E202 · E206 · E207 · E3xx · E401 · E501 · E506 · E601<br>
**Preconditions**  ｜ `Connected` · `Faulted`<br>
**Postconditions** ｜ `Connected`<br>
**Notes**          ｜ `actuator_safety_policy` 필드 값이 허용하는 액추에이터 오류만 남으면 SDK가 warning log를 남기고 `Connected`
상태로 전환합니다. 복구 순서는 [6.9.3 Faulted 상태](../06_cpp_usage_guide.md#93-faulted-상태)에 있습니다

---

### `Hand::set_command()`

```cpp
bool set_command(const Idle& command) noexcept;
bool set_command(const JointPositionCommand& command) noexcept;
bool set_command(const JointImpedanceCommand& command) noexcept;
bool set_command(const ActuatorPositionCommand& command) noexcept;
bool set_command(const ActuatorEffortCommand& command) noexcept;
```

명령 구조체의 타입에 따라 명령을 처리하는 controller가 달라집니다. 로봇 핸드는 다음 주기부터 전달한 명령으로 제어되고,
명령은 다음 `set_command()` 호출이 `true`를 반환할 때까지 유지됩니다. SDK는 관절 명령의 `target` 필드를 동작 범위 안으로
투영합니다([12. 관절 동작 범위](../12_workspace_limits.md)). 길이와 값의 검사 조건은
[`types/command.hpp` 헤더의 검사](types_command.md#검사)에 있습니다.

**Parameters**     ｜ `command`: 명령 구조체 5개 중 하나<br>
**Returns**        ｜ 명령을 허용하면 `true`, 거부하면 `false`. 거부할 때의 error code는 E109(`Idle`은 제외) · E112(`Idle`은 제외) ·
E202 · E204 · E205 · E207 · E901 · `Faulted` 상태로 전환한 원인의 error code<br>
**Preconditions**  ｜ `Running` 상태이고 `homing_state` 필드 값이 `Succeeded`<br>
**Notes**          ｜ 거부하면 SDK가 직전 명령을 계속 송신하고 거부 사유를 log에 남깁니다

---

### `Hand::get_command_mode()`

```cpp
[[nodiscard]] CommandMode get_command_mode() const;
```

마지막으로 설정된 명령의 `CommandMode` 값을 반환합니다. `set_command()` 함수에 전달한 명령과 SDK가 설정한 명령(`run()` 함수
뒤의 위치 유지, `stop()` 함수 뒤의 `Idle` 등)이 모두 대상입니다.

**Returns**        ｜ [`CommandMode`](types_command.md#commandmode-열거형) 값<br>
**Throws**         ｜ E207

---

### `Hand::set_max_effort()`

```cpp
bool set_max_effort(double limit) noexcept;
bool set_max_effort(const std::vector<double>& limit) noexcept;
```

max effort(액추에이터 effort의 상한)를 설정합니다. `double` 값을 전달하면 모든 액추에이터에 같은 값을, vector를
전달하면 액추에이터마다 다른 값을 적용합니다.

**Parameters**     ｜ `limit`: 단위는 정격 전류의 0.1%. 0~2000 밖의 값은 `0` 또는 `2000`으로 제한해 적용. vector의 길이는
[`actuator_count`](types_description.md#handdescription-구조체) 필드 값<br>
**Returns**        ｜ 요청을 허용하면 `true`, 거부하면 `false`. 거부할 때의 error code는 E105(NaN 또는 Inf가 있는 경우) ·
E109(vector의 길이가 `actuator_count` 필드 값과 다른 경우) · E207 · E901<br>
**Notes**          ｜ 거부하면 SDK가 거부 사유를 log에 남깁니다. lifecycle과 무관하게 호출할 수 있고, 설정한 값은
[`clear_fault()`](#handclear_fault)·[`disconnect()`](#handdisconnect) 함수 뒤에도 유지됩니다

---

### `Hand::get_max_effort()`

```cpp
[[nodiscard]] std::vector<double> get_max_effort() const;
```

적용 중인 max effort를 반환합니다.

**Returns**        ｜ 액추에이터별 max effort(정격 전류의 0.1%), 길이 [`actuator_count`](types_description.md#handdescription-구조체).
설정하지 않았으면 모두 `1000`<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ lifecycle과 무관하게 호출할 수 있습니다

---

### `Hand::set_controller_config()`

```cpp
bool set_controller_config(const JointPositionConfig& config) noexcept;
bool set_controller_config(const JointImpedanceConfig& config) noexcept;
```

joint position controller나 joint impedance controller의 설정을 변경합니다. 변경한 설정은 다음 주기부터 적용됩니다.

**Parameters**     ｜ `config`: [`JointPositionConfig`](types_config.md#jointpositionconfig-구조체)나
[`JointImpedanceConfig`](types_config.md#jointimpedanceconfig-구조체) 구조체<br>
**Returns**        ｜ 요청을 허용하면 `true`, 거부하면 `false`. 거부할 때의 error code는 E106 · E107 · E108(필드 값이 NaN 또는 Inf이거나
허용 범위 밖인 경우) · E109(`stiffness`의 길이가 [`active_joint_count`](types_description.md#handdescription-구조체)
필드 값과 다른 경우) · E207 · E901<br>
**Notes**          ｜ lifecycle과 무관하게 호출할 수 있고, 거부하면 SDK가 거부 사유를 log에 남깁니다. 전달하지 않은 controller의
설정은 바뀌지 않습니다

---

### `Hand::get_joint_position_config()`

```cpp
[[nodiscard]] JointPositionConfig get_joint_position_config() const;
```

적용 중인 joint position controller 설정을 반환합니다.

**Returns**        ｜ [`JointPositionConfig`](types_config.md#jointpositionconfig-구조체) 구조체. 설정하지 않았으면 기본값<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ lifecycle과 무관하게 호출할 수 있습니다

---

### `Hand::get_joint_impedance_config()`

```cpp
[[nodiscard]] JointImpedanceConfig get_joint_impedance_config() const;
```

적용 중인 joint impedance controller 설정을 반환합니다.

**Returns**        ｜ [`JointImpedanceConfig`](types_config.md#jointimpedanceconfig-구조체) 구조체. 설정하지 않았으면 기본값<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ lifecycle과 무관하게 호출할 수 있습니다

---

### `Hand::set_workspace_clamp()`

```cpp
bool set_workspace_clamp(WorkspaceClamp mode) noexcept;
```

[`set_command()`](#handset_command) 함수가 관절 명령의 `target` 필드를 동작 범위 안으로 투영하는 방식을 설정합니다.
변경한 방식은 다음 `set_command()` 호출부터 적용되고, 이미 전달한 명령의 `target` 필드는 다시 투영하지 않습니다.

**Parameters**     ｜ `mode`: [`WorkspaceClamp`](types_config.md#workspaceclamp-열거형) 값<br>
**Returns**        ｜ 요청을 허용하면 `true`, 거부하면 `false`. 거부할 때의 error code는 E113(`WorkspaceClamp`에 정의되지 않은
값) · E207 · E901<br>
**Notes**          ｜ lifecycle과 무관하게 호출할 수 있고, 설정한 방식은 [`clear_fault()`](#handclear_fault)·
[`disconnect()`](#handdisconnect) 함수 뒤에도 유지됩니다. 범위 모델은 [12. 관절 동작 범위](../12_workspace_limits.md)에 있습니다

---

### `Hand::get_workspace_clamp()`

```cpp
[[nodiscard]] WorkspaceClamp get_workspace_clamp() const;
```

적용 중인 동작 범위 clamp 방식을 반환합니다.

**Returns**        ｜ [`WorkspaceClamp`](types_config.md#workspaceclamp-열거형) 값. 설정하지 않았으면 `Nearest`<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ lifecycle과 무관하게 호출할 수 있습니다

---

### `Hand::set_tactile_bias()`

```cpp
bool set_tactile_bias() noexcept;
```

촉각 bias 설정을 요청하고 바로 반환합니다. 다음 주기의 raw 값이 bias가 되고, bias를 설정한 주기부터
[`HandState`](types_state.md#handstate-구조체) 구조체의 `tactile` 필드는 raw 값에서 bias를 뺀 값(음수 가능)입니다. SDK는
bias를 설정한 주기에 `tactile bias set` 줄을 log에 남깁니다.

**Returns**        ｜ 요청을 허용하면 `true`, 거부하면 `false`. 거부할 때의 error code는 E202 · E207 · E901 · `Faulted` 상태로 전환한
원인의 error code<br>
**Preconditions**  ｜ `Connected` · `Running`<br>
**Notes**          ｜ 아무것도 로봇 핸드에 닿지 않은 상태에서 호출하십시오. 거부하면 SDK가 거부 사유를 log에 남기고, 설정된 bias는
[`reset_tactile_bias()`](#handreset_tactile_bias) 함수를 호출할 때까지 [`clear_fault()`](#handclear_fault)·
[`disconnect()`](#handdisconnect) 함수 뒤에도 유지됩니다

---

### `Hand::reset_tactile_bias()`

```cpp
bool reset_tactile_bias() noexcept;
```

촉각 bias를 `0`으로 초기화하도록 요청하고 바로 반환합니다. 다음 주기부터
[`HandState`](types_state.md#handstate-구조체) 구조체의 `tactile` 필드는 raw 값이고, SDK가 `tactile bias reset` 줄을 log에
남깁니다.

**Returns**        ｜ 요청을 허용하면 `true`, 거부하면 `false`. 거부할 때의 error code는 E202 · E207 · E901 · `Faulted` 상태로 전환한
원인의 error code<br>
**Preconditions**  ｜ `Connected` · `Running`<br>
**Notes**          ｜ 거부하면 SDK가 거부 사유를 log에 남깁니다

---

### `Hand::get_tactile_bias()`

```cpp
[[nodiscard]] TactileState get_tactile_bias() const;
```

[`set_tactile_bias()`](#handset_tactile_bias) 함수로 설정한 촉각 bias를 반환합니다.

**Returns**        ｜ [`TactileState`](types_state.md#tactilestate-클래스) 객체. 설정하지 않았거나 `reset_tactile_bias()`를
호출한 뒤에는 모두 `0`<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ lifecycle과 무관하게 호출할 수 있습니다

---

### `Hand::get_lifecycle()`

```cpp
[[nodiscard]] HandLifecycle get_lifecycle() const;
```

현재 lifecycle을 반환합니다. [`get_diagnostics()`](#handget_diagnostics) 함수로 읽은 `Diagnostics` 구조체의
`lifecycle` 필드와 같은 값입니다.

**Returns**        ｜ [`HandLifecycle`](types_state.md#handlifecycle-열거형) 값<br>
**Throws**         ｜ E207

---

### `Hand::get_state()`

```cpp
void get_state(HandState& out) const;
```

액추에이터·관절·촉각 센서·명령의 최신 상태를 `out` 인자에 씁니다. `out` 인자에는
`HandState state(hand.get_description());`처럼 생성한 `HandState` 객체를 전달합니다.

**Parameters**     ｜ `out`: 값을 쓸 [`HandState`](types_state.md#handstate-구조체) 객체<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ 한 번 호출로 읽은 값은 모두 같은 주기의 값이고, `get_diagnostics()` 함수로 읽은 값과는 다른 주기의 값일
수 있습니다. `Faulted` 상태에서는 제어·통신 루프가 멈춘 주기의 값으로 고정됩니다

---

### `Hand::get_diagnostics()`

```cpp
void get_diagnostics(Diagnostics& out) const;
```

로봇 핸드와 제어·통신 루프의 최신 상태를 `out` 인자에 씁니다. `out` 인자에는
`Diagnostics diagnostics(hand.get_description());`처럼 생성한 `Diagnostics` 객체를 전달합니다.

**Parameters**     ｜ `out`: 값을 쓸 [`Diagnostics`](types_diagnostics.md#diagnostics-구조체) 객체<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ `lifecycle`·`error_code`·`homing_state`·`rejected_command_count` 필드와 `actuator_health` 필드의 `issue`
필드는 호출한 순간의 값, 나머지 필드는 마지막 주기의 값입니다

---

### `Hand::get_hand_info()`

```cpp
[[nodiscard]] HandInfo get_hand_info() const;
```

연결할 때 로봇 핸드가 보고한 정보를 반환합니다.

**Returns**        ｜ [`HandInfo`](types_description.md#handinfo-구조체) 구조체<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ 현재 로봇 핸드는 정보를 보고하지 않으므로 `HandInfo` 구조체의 모든 필드가 비어 있습니다

---

### `Hand::get_description()`

```cpp
[[nodiscard]] const HandDescription& get_description() const;
```

[`HandConfig`](types_config.md#handconfig-구조체) 구조체의 `hand_model` 필드에 지정한 로봇 핸드 모델의 배열 길이·이름·순서를
반환합니다. [`connect()`](#handconnect) 함수를 호출하기 전에도 호출할 수 있습니다.

**Returns**        ｜ [`HandDescription`](types_description.md#handdescription-구조체) 구조체의 참조. 프로그램이 끝날 때까지 유효<br>
**Throws**         ｜ 없음<br>
**Notes**          ｜ `HandCore` 객체를 파기한 뒤에도 같은 값을 반환합니다
