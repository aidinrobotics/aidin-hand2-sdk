[← C++ API Reference](../07_cpp_api_reference.md) | [English](../../en/07_cpp_api_reference/hand.md) | 한국어

# `hand/hand.hpp`

| 심볼 | 종류 | 설명 |
|---|---|---|
| [`Hand`](#hand-클래스) | 클래스 | 연결·제어·조회를 하는 핸들 |

---

## `Hand` 클래스

[`HandManager::create()`](hand_manager.md#handmanagercreate) 함수로 얻고
[`HandManager::destroy()`](hand_manager.md#handmanagerdestroy) 함수로 파기합니다. 복사할 수 없고 이동만 할 수 있으며,
멤버 함수는 여러 스레드에서 호출할 수 있습니다.

실패하면 [`Exception`](types_error.md#exception-클래스) 클래스를 던집니다. `set_*()` 함수와
[`reset_tactile_bias()`](#handreset_tactile_bias)는 거부하면 `false`를 반환합니다. 어느 상태에서 어느 함수를 호출할 수
있는지는 [6.2.2 상태 전이 호출](../06_cpp_usage_guide.md#22-상태-전이-호출)에 있습니다.

| 그룹 | 멤버 | 설명 |
|---|---|---|
| Connection | [`connect()`](#handconnect) | CAN에 연결하고 수신 시작 |
| | [`disconnect()`](#handdisconnect) | `Running` 상태이면 stop한 뒤 연결 해제 |
| Operation | [`run()`](#handrun) | 액추에이터 enable을 확인하고 제어 시작 |
| | [`stop()`](#handstop) | 액추에이터의 stop을 확인하고 `Connected`로 |
| | [`home()`](#handhome) | 호밍, 완료까지 대기 |
| | [`clear_fault()`](#handclear_fault) | 액추에이터 오류를 해제하고 `Connected`로 |
| Command | [`set_command()`](#handset_command) | 명령을 전달하고 controller 선택 |
| | [`get_command_mode()`](#handget_command_mode) | 마지막으로 받은 명령의 mode |
| Config | [`set_max_effort()`](#handset_max_effort) | 액추에이터 전류 상한 설정 |
| | [`get_max_effort()`](#handget_max_effort) | 적용 중인 전류 상한 |
| | [`set_controller_config()`](#handset_controller_config) | joint position 필터나 joint impedance gain 설정 |
| | [`get_joint_position_config()`](#handget_joint_position_config) | 적용 중인 joint position controller 설정 |
| | [`get_joint_impedance_config()`](#handget_joint_impedance_config) | 적용 중인 joint impedance controller 설정 |
| | [`set_workspace_clamp()`](#handset_workspace_clamp) | 동작 범위 밖 관절 명령을 범위 안으로 옮기는 방식 설정 |
| | [`get_workspace_clamp()`](#handget_workspace_clamp) | 적용 중인 동작 범위 clamp 방식 |
| Tactile | [`set_tactile_bias()`](#handset_tactile_bias) | 다음 주기의 촉각 raw 값을 bias로 설정 |
| | [`reset_tactile_bias()`](#handreset_tactile_bias) | 촉각 bias를 `0`으로 초기화 |
| | [`get_tactile_bias()`](#handget_tactile_bias) | 설정된 촉각 bias |
| Observation | [`get_lifecycle()`](#handget_lifecycle) | 관측된 lifecycle |
| | [`get_state()`](#handget_state) | 로봇 핸드에서 읽은 값 |
| | [`get_diagnostics()`](#handget_diagnostics) | 통신·제어·통신 루프·액추에이터 상태 |
| | [`get_hand_info()`](#handget_hand_info) | 로봇 핸드가 알려 준 정보 |
| | [`get_description()`](#handget_description) | 모델이 정하는 배열 길이·이름·순서 |

---

### `Hand::connect()`

```cpp
void connect();
```

CAN에 연결하고, [`connection_mode`](types_config.md#handconfig-구조체) 필드가 정한 로봇 핸드의 데이터를 모두 수신할 때까지
최대 10 s 기다립니다. 토크는 걸리지 않습니다. 기다리는 동안 다른 스레드가 `disconnect()` 함수를 호출하거나 hand를 파기하면
예외 없이 반환하고, lifecycle은 `Disconnected`입니다.

**Throws**         ｜ E111 · E201 · E207 · E3xx · E401 · E601<br>
**Preconditions**  ｜ `Disconnected` · `Connected`(즉시 반환)<br>
**Postconditions** ｜ `Connected`<br>
**Notes**          ｜ 애플리케이션이 시그널 핸들러를 설치하지 않았고 막지도 않은 아래 시그널에 SDK가 시그널 핸들러를 설치합니다. SDK의 시그널
핸들러는 `Running` 상태인 hand에 stop을 송신하고 stderr에 `[aidin_hand2] stop sent before the signal acts` 줄을 남긴 뒤
시그널의 기본 동작을 따릅니다

| 시그널 | 이후 |
|---|---|
| `SIGHUP` `SIGINT` `SIGQUIT` `SIGPIPE` `SIGTERM` `SIGABRT` `SIGBUS` `SIGFPE` `SIGILL` `SIGSEGV` | 프로그램 종료 |
| `SIGTSTP`(`Ctrl-Z`) `SIGTTIN` `SIGTTOU` | 프로그램 일시 정지. `SIGCONT`로 재개하면 hand는 `Connected` 상태 |

---

### `Hand::disconnect()`

```cpp
void disconnect();
```

`Running` 상태이면 액추에이터의 stop을 확인(최대 1 s, 확인 대상은 [`stop()`](#handstop) 함수와 같음)한 뒤 CAN 연결을
끊습니다. 직전 명령은 [`Idle`](types_command.md#idle-구조체)로 지워집니다.

**Throws**         ｜ E207 · E307 · E402 · E505<br>
**Preconditions**  ｜ 모든 상태. `Disconnected`이면 즉시 반환<br>
**Postconditions** ｜ `Disconnected`<br>
**Notes**          ｜ stop을 확인하지 못해도 연결은 끊은 뒤 예외를 던집니다

---

### `Hand::run()`

```cpp
void run();
```

액추에이터를 enable하고 제어를 시작합니다. [`auto_home`](types_config.md#handconfig-구조체)`=true`이고
[`homing_state`](types_state.md#homingstate-열거형) 필드가 `Succeeded`가 아니면 [`home()`](#handhome) 함수와 같은 호밍부터
합니다.

- 성공: [`disabled_actuators`](types_config.md#handconfig-구조체) 필드의 액추에이터와 오류를 보고한 액추에이터를 뺀 나머지가
  모두 enable됨(최대 4 s). 첫 명령이 올 때까지 enable한 순간의 측정 위치를 유지
- 시작 검사: 촉각 데이터 수신 끊김(촉각 safety policy가 `Safe`·`StrictSafe`일 때), 데이터를 송신하지 않은 액추에이터,
  액추에이터 safety policy가 허용하지 않는 액추에이터 오류가 있으면 상태를 변경하지 않고 거부
- 실패: 명령은 `Idle`, lifecycle은 `Connected`. stop을 확인하지 못하면 `Faulted`
- 중단: 기다리는 동안 다른 스레드가 `stop()`·`disconnect()` 함수를 호출하거나 hand를 파기하면 stop을 확인한 뒤 예외 없이
  반환. lifecycle은 `stop()` 함수이면 `Connected`, `disconnect()` 함수와 파기이면 `Disconnected`. stop을 확인하지 못하면
  `Faulted` 상태가 되고 예외를 던짐

**Throws**         ｜ E104 · E202 · E207 · E307 · E402 · E403 · E501 · E502 · E503 · E504(`auto_home`일 때) · E505<br>
**Preconditions**  ｜ `Connected` · `Running`(즉시 반환)<br>
**Postconditions** ｜ `Running`

---

### `Hand::stop()`

```cpp
void stop();
```

stop을 요청하고, [`disabled_actuators`](types_config.md#handconfig-구조체) 필드의 액추에이터와 오류를 보고한 액추에이터를 뺀
나머지가 stop 상태에 도달한 것을 확인한 뒤 `Connected` 상태로 돌아갑니다. 직전 명령은
[`Idle`](types_command.md#idle-구조체)로 지워집니다.

**Throws**         ｜ E202 · E207 · E307 · E402 · E505<br>
**Preconditions**  ｜ `Connected`(즉시 반환) · `Running`<br>
**Postconditions** ｜ `Connected`<br>
**Notes**          ｜ 1 s 안에 확인하지 못하면 `Faulted` 상태가 되고, 액추에이터가 마지막 명령을 유지하고 있을 수
있습니다

---

### `Hand::home()`

```cpp
void home();
```

호밍을 시작하고 끝날 때까지 최대 22 s 기다립니다.

- 시작 검사: [`run()`](#handrun) 함수와 같음
- 성공: 모든 액추에이터가 엔코더 카운트 `1000`을 유지
- 실패: `homing_state` 필드는 `Failed`, 명령은 `Idle`, lifecycle은 `Connected`
- 중단: [`run()`](#handrun) 함수와 같음. `homing_state` 필드는 `Succeeded`가 아님

**Throws**         ｜ E104 · E202 · E207 · E307 · E402 · E403 · E501 · E502 · E504 · E505<br>
**Preconditions**  ｜ `Connected` · `Running`<br>
**Postconditions** ｜ `Running`, `homing_state = Succeeded`<br>
**Notes**          ｜ 손가락이 hard stop까지 움직입니다. 주의 사항과 단계별 시간은 [6.3 호밍](../06_cpp_usage_guide.md#3-호밍)에
있습니다

---

### `Hand::clear_fault()`

```cpp
void clear_fault();
```

액추에이터 오류를 해제하고 `Connected` 상태로 돌아갑니다.

- `Faulted` 상태에서 호출: 다시 연결(최대 10 s)하고 연결이 안정될 때까지 기다린 뒤(최대 2 s) 액추에이터 오류를
  해제(최대 1 s). `homing_state` 필드는
  `NotRun`, 명령은 `Idle`이 됨
- `Connected` 상태에서 호출: 연결을 유지한 채 액추에이터 오류만 해제(최대 1 s). 연결 직후이면 연결이 안정될 때까지 먼저
  기다림(최대 2 s). `homing_state` 필드는 유지
- 실패: 호출한 상태로 남음. `Faulted` 상태이면 그 실패의 error code가 원인이 됨
- 중단: 기다리는 동안 다른 스레드가 `stop()`·`disconnect()` 함수를 호출하거나 hand를 파기하면 예외 없이 반환. lifecycle은
  `stop()` 함수이면 호출한 상태, `disconnect()` 함수와 파기이면 `Disconnected`. `Faulted` 상태이면 원인은 호출 전과 같음

**Throws**         ｜ E111 · E202 · E206 · E207 · E3xx · E401 · E501 · E506 · E601<br>
**Preconditions**  ｜ `Connected` · `Faulted`<br>
**Postconditions** ｜ `Connected`<br>
**Notes**          ｜ 액추에이터 safety policy가 허용하는 오류만 남으면 warning log를 남기고 예외 없이 `Connected` 상태로 돌아갑니다. 복구 순서는
[6.9.3 Faulted 상태](../06_cpp_usage_guide.md#93-faulted-상태)에 있습니다

---

### `Hand::set_command()`

```cpp
bool set_command(const Idle& command) noexcept;
bool set_command(const JointPositionCommand& command) noexcept;
bool set_command(const JointImpedanceCommand& command) noexcept;
bool set_command(const ActuatorPositionCommand& command) noexcept;
bool set_command(const ActuatorEffortCommand& command) noexcept;
```

인자 type에 따라 controller가 달라집니다. 로봇 핸드는 다음 주기부터 전달한 명령으로 제어되고, 명령은 다음
`set_command()` 호출이 `true`를 반환할 때까지 유지됩니다. 관절 명령은 동작 범위 안으로 자동 투영됩니다([12. 관절 동작 범위](../12_workspace_limits.md)).
길이와 값의 검사 조건은 [검사](types_command.md#검사)에 있습니다.

**Parameters**     ｜ `command`: 명령 5종 중 하나<br>
**Returns**        ｜ 명령을 허용하면 `true`, 거부하면 `false`. 거부할 때의 error code는 E109(`Idle`은 제외) · E112(`Idle`은 제외) ·
E202 · E204 · E205 · E207 · E901 · `Faulted` 상태로 만든 사건의 error code<br>
**Preconditions**  ｜ `Running` 상태이고 `homing_state` 필드가 `Succeeded`<br>
**Notes**          ｜ 거부하면 직전 명령이 계속 나가고 SDK가 사유를 log에 남깁니다

---

### `Hand::get_command_mode()`

```cpp
[[nodiscard]] CommandMode get_command_mode() const;
```

마지막으로 받은 명령의 mode를 반환합니다. SDK가 직접 설정한 명령(`run()` 뒤의 위치 유지, `stop()` 함수가 지운 `Idle` 등)도
포함합니다.

**Returns**        ｜ [`CommandMode`](types_command.md#commandmode-열거형)<br>
**Throws**         ｜ E207

---

### `Hand::set_max_effort()`

```cpp
bool set_max_effort(double limit) noexcept;
bool set_max_effort(const std::vector<double>& limit) noexcept;
```

액추에이터 전류 상한을 설정합니다. `double`은 전체 공통, vector는 액추에이터별입니다.

**Parameters**     ｜ `limit`: 정격 전류의 0.1% 단위. `[0, 2000]` 밖의 값은 그 범위로 제한됩니다. vector의 길이는
[`actuator_count`](types_description.md#handdescription-구조체)<br>
**Returns**        ｜ 허용하면 `true`, 거부하면 `false`. 거부할 때의 error code는 E105(NaN·Inf) · E109(vector 길이가 `actuator_count`와
다름) · E207 · E901<br>
**Notes**          ｜ 거부하면 기존 상한을 유지하고 사유를 SDK log에 남깁니다. lifecycle과 무관하게 호출할 수 있고,
[`clear_fault()`](#handclear_fault) 함수와
[`disconnect()`](#handdisconnect) 뒤에도 유지됩니다

---

### `Hand::get_max_effort()`

```cpp
[[nodiscard]] std::vector<double> get_max_effort() const;
```

적용 중인 액추에이터 전류 상한을 반환합니다.

**Returns**        ｜ 액추에이터별 상한(정격 전류의 0.1%), 길이 [`actuator_count`](types_description.md#handdescription-구조체).
설정하지 않았으면 모두 `1000`<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ lifecycle과 무관하게 호출할 수 있습니다

---

### `Hand::set_controller_config()`

```cpp
bool set_controller_config(const JointPositionConfig& config) noexcept;
bool set_controller_config(const JointImpedanceConfig& config) noexcept;
```

joint position controller의 필터나 joint impedance controller의 gain을 설정합니다. 새 설정은 다음 주기부터
적용됩니다.

**Parameters**     ｜ `config`: [`JointPositionConfig`](types_config.md#jointpositionconfig-구조체)나
[`JointImpedanceConfig`](types_config.md#jointimpedanceconfig-구조체)<br>
**Returns**        ｜ 허용하면 `true`, 거부하면 `false`. 거부할 때의 error code는 E106 · E107 · E108(필드가 non-finite이거나 허용
범위 밖) · E109(`stiffness` 길이가 [`active_joint_count`](types_description.md#handdescription-구조체)와 다름) · E207 · E901<br>
**Notes**          ｜ lifecycle과 무관하게 호출할 수 있습니다. 거부하면 기존 설정을 유지하고 사유를 SDK log에 남깁니다.
전달하지 않은 controller의 설정은 바뀌지 않습니다

---

### `Hand::get_joint_position_config()`

```cpp
[[nodiscard]] JointPositionConfig get_joint_position_config() const;
```

적용 중인 joint position 설정을 반환합니다.

**Returns**        ｜ [`JointPositionConfig`](types_config.md#jointpositionconfig-구조체). 설정하지 않았으면 기본값<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ lifecycle과 무관하게 호출할 수 있습니다

---

### `Hand::get_joint_impedance_config()`

```cpp
[[nodiscard]] JointImpedanceConfig get_joint_impedance_config() const;
```

적용 중인 joint impedance 설정을 반환합니다.

**Returns**        ｜ [`JointImpedanceConfig`](types_config.md#jointimpedanceconfig-구조체). 설정하지 않았으면 기본값<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ lifecycle과 무관하게 호출할 수 있습니다

---

### `Hand::set_workspace_clamp()`

```cpp
bool set_workspace_clamp(WorkspaceClamp mode) noexcept;
```

[`set_command()`](#handset_command) 함수가 관절 명령의 `target`을 동작 범위 안으로 옮기는 방식을 설정합니다. 새 방식은
다음 `set_command()` 호출부터 적용되고, 이미 전달한 명령의 `target`은 다시 옮기지 않습니다.

**Parameters**     ｜ `mode`: [`WorkspaceClamp`](types_config.md#workspaceclamp-열거형) 값<br>
**Returns**        ｜ 허용하면 `true`, 거부하면 `false`. 거부할 때의 error code는 E113(`WorkspaceClamp`에 정의되지 않은 값) · E207 ·
E901<br>
**Notes**          ｜ lifecycle과 무관하게 호출할 수 있고, [`clear_fault()`](#handclear_fault) 함수와
[`disconnect()`](#handdisconnect) 뒤에도 유지됩니다. 범위 모델은 [관절 동작 범위](../12_workspace_limits.md)에 있습니다

---

### `Hand::get_workspace_clamp()`

```cpp
[[nodiscard]] WorkspaceClamp get_workspace_clamp() const;
```

적용 중인 동작 범위 clamp 방식을 반환합니다.

**Returns**        ｜ [`WorkspaceClamp`](types_config.md#workspaceclamp-열거형). 설정하지 않았으면 `Nearest`<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ lifecycle과 무관하게 호출할 수 있습니다

---

### `Hand::set_tactile_bias()`

```cpp
bool set_tactile_bias() noexcept;
```

촉각 bias 설정을 요청하고 바로 반환합니다. 다음 주기의 raw 값이 bias가 되고, 그 주기부터
[`HandState`](types_state.md#handstate-구조체)의 `tactile` 필드는 raw 값에서 bias를 뺀 값(음수 가능)입니다. SDK는 적용된 주기를
log에 `tactile bias set` 줄로 남깁니다.

**Returns**        ｜ 요청을 허용하면 `true`, 거부하면 `false`. 거부할 때의 error code는 E202 · E207 · E901 · `Faulted` 상태로 만든
사건의 error code<br>
**Preconditions**  ｜ `Connected` · `Running`<br>
**Notes**          ｜ 거부하면 사유를 SDK log에 남깁니다. 접촉이 없을 때 호출하십시오. bias는
[`reset_tactile_bias()`](#handreset_tactile_bias) 함수까지 유지되고 [`clear_fault()`](#handclear_fault)·
[`disconnect()`](#handdisconnect) 뒤에도 남습니다

---

### `Hand::reset_tactile_bias()`

```cpp
bool reset_tactile_bias() noexcept;
```

bias를 `0`으로 되돌리도록 요청하고 바로 반환합니다. 다음 주기부터 [`HandState`](types_state.md#handstate-구조체) 구조체의
`tactile` 필드는 raw 값이고, SDK가 log에 `tactile bias reset` 줄을 남깁니다.

**Returns**        ｜ 요청을 허용하면 `true`, 거부하면 `false`. 거부할 때의 error code는 E202 · E207 · E901 · `Faulted` 상태로 만든
사건의 error code<br>
**Preconditions**  ｜ `Connected` · `Running`<br>
**Notes**          ｜ 거부하면 사유를 SDK log에 남깁니다

---

### `Hand::get_tactile_bias()`

```cpp
[[nodiscard]] TactileState get_tactile_bias() const;
```

[`set_tactile_bias()`](#handset_tactile_bias) 함수로 설정한 촉각 bias를 반환합니다.

**Returns**        ｜ [`TactileState`](types_state.md#tactilestate-클래스). 설정하지 않았거나 reset 뒤에는 모두 `0`<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ lifecycle과 무관하게 호출할 수 있습니다

---

### `Hand::get_lifecycle()`

```cpp
[[nodiscard]] HandLifecycle get_lifecycle() const;
```

로봇 핸드가 실제로 도달한 lifecycle을 반환합니다. [`get_diagnostics()`](#handget_diagnostics) 함수의 `lifecycle`
필드와 같은 값입니다.

**Returns**        ｜ [`HandLifecycle`](types_state.md#handlifecycle-열거형)<br>
**Throws**         ｜ E207

---

### `Hand::get_state()`

```cpp
void get_state(HandState& out) const;
```

로봇 핸드에서 읽은 최신 값을 `out` 인자에 씁니다. `out` 인자는 `HandState state(hand.get_description());`처럼
만들어 전달합니다.

**Parameters**     ｜ `out`: 값을 받을 [`HandState`](types_state.md#handstate-구조체)<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ 한 번 호출로 얻은 값은 모두 같은 주기의 값이고, `get_diagnostics()`로 읽은 값과는 다른 주기일
수 있습니다. `Faulted` 상태에서는 제어·통신 루프가 멈춘 때의 값으로 고정됩니다

---

### `Hand::get_diagnostics()`

```cpp
void get_diagnostics(Diagnostics& out) const;
```

통신, 제어·통신 루프, 액추에이터의 최신 상태를 `out` 인자에 씁니다. `out` 인자는
`Diagnostics diagnostics(hand.get_description());`처럼 만들어 전달합니다.

**Parameters**     ｜ `out`: 값을 받을 [`Diagnostics`](types_diagnostics.md#diagnostics-구조체)<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ `lifecycle`·`error_code`·`homing_state`·`rejected_command_count` 필드와 `actuator_health`의 `issue`
필드는 호출한 순간의 값, 나머지 필드는 마지막 주기의 값입니다

---

### `Hand::get_hand_info()`

```cpp
[[nodiscard]] HandInfo get_hand_info() const;
```

로봇 핸드가 연결할 때 알려 준 정보를 반환합니다.

**Returns**        ｜ [`HandInfo`](types_description.md#handinfo-구조체)<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ 이 버전의 로봇 핸드는 정보를 알려 주지 않으므로 모든 필드가 비어 있습니다

---

### `Hand::get_description()`

```cpp
[[nodiscard]] const HandDescription& get_description() const;
```

이 hand의 모델이 정하는 배열 길이·이름·순서를 반환합니다. 모델은 [`HandConfig`](types_config.md#handconfig-구조체) 구조체의
`hand_model` 필드로 정해지므로 [`connect()`](#handconnect) 전에도 호출할 수 있습니다.

**Returns**        ｜ [`HandDescription`](types_description.md#handdescription-구조체) 구조체의 참조. 프로그램이 끝날 때까지 유효<br>
**Throws**         ｜ 없음<br>
**Notes**          ｜ 파기된 핸들에서도 같은 값을 반환합니다
