[← C++ API Reference](../07_cpp_api_reference.md) | [English](../../en/07_cpp_api_reference/hand.md) | 한국어

# `hand/hand.hpp`

| 심볼 | 종류 | 설명 |
|---|---|---|
| [`Hand`](#hand) | class | 연결·제어·조회를 하는 handle |

---

## `Hand`

[`HandManager::create()`](hand_manager.md#handmanagercreate)로 얻고
[`HandManager::destroy()`](hand_manager.md#handmanagerdestroy)로 파기합니다. 복사할 수 없고 이동만 할 수 있으며,
메서드는 여러 스레드에서 호출할 수 있습니다.

실패하면 [`Exception`](types_error.md#exception--stdruntime_error)을 던집니다. `set_*()` 함수와
[`reset_tactile_bias()`](#handreset_tactile_bias)는 거부하면 `false`를 반환합니다. 어느 상태에서 어느 함수를 호출할 수
있는지는 [6.2.2 상태 전이 호출](../06_cpp_usage_guide.md#22-상태-전이-호출)에 있습니다.

| 그룹 | 멤버 | 설명 |
|---|---|---|
| Connection | [`connect()`](#handconnect) | CAN에 연결하고 수신 시작 |
| | [`disconnect()`](#handdisconnect) | `Running` 상태이면 stop한 뒤 연결 끊음 |
| | [`clear_fault()`](#handclear_fault) | actuator 오류를 해제하고 `Connected`로 |
| Operation | [`run()`](#handrun) | actuator enable을 확인하고 제어 시작 |
| | [`stop()`](#handstop) | actuator의 stop을 확인하고 `Connected`로 |
| | [`home()`](#handhome) | homing, 완료까지 대기 |
| Command | [`set_command()`](#handset_command) | 명령을 넘기고 controller 선택 |
| | [`get_command_mode()`](#handget_command_mode) | 마지막으로 받은 명령의 mode |
| Config | [`set_max_effort()`](#handset_max_effort) | actuator 전류 상한 설정 |
| | [`get_max_effort()`](#handget_max_effort) | 적용 중인 전류 상한 |
| | [`set_controller_config()`](#handset_controller_config) | joint position filter나 joint impedance gain 설정 |
| | [`get_joint_position_config()`](#handget_joint_position_config) | 적용 중인 joint position controller 설정 |
| | [`get_joint_impedance_config()`](#handget_joint_impedance_config) | 적용 중인 joint impedance controller 설정 |
| Tactile | [`set_tactile_bias()`](#handset_tactile_bias) | 다음 cycle의 tactile raw 값을 bias로 설정 |
| | [`reset_tactile_bias()`](#handreset_tactile_bias) | tactile bias를 `0`으로 되돌림 |
| | [`get_tactile_bias()`](#handget_tactile_bias) | 설정된 tactile bias |
| Observation | [`get_lifecycle()`](#handget_lifecycle) | 관측된 lifecycle |
| | [`get_state()`](#handget_state) | 로봇 핸드에서 읽은 값 |
| | [`get_diagnostics()`](#handget_diagnostics) | 통신·제어·통신 루프·actuator 상태 |
| | [`get_hand_info()`](#handget_hand_info) | 로봇 핸드가 알려 준 정보 |
| | [`get_description()`](#handget_description) | 모델이 정하는 배열 길이·이름·순서 |

---

### `Hand::connect()`

```cpp
void connect();
```

CAN에 연결하고, [`connection_mode`](types_config.md#handconfig) 필드가 정한 로봇 핸드의 프레임이 모두 도착할 때까지
최대 10초 기다립니다. 토크는 걸리지 않습니다.

**Throws**         ｜ E111 · E201 · E203 · E207 · E3xx · E401 · E601<br>
**Preconditions**  ｜ `Disconnected` · `Connected`(no-op)<br>
**Postconditions** ｜ `Connected`<br>
**Notes**          ｜ 애플리케이션이 처리기를 설치하지 않았고 막지도 않은 아래 signal에 SDK가 처리기를 설치합니다. 처리기는
`Running` 상태인 hand에 stop을 보내고 stderr에 `[aidin_hand2] stop sent before the signal acts` 줄을 남긴 뒤
signal의 기본 동작을 따릅니다

| signal | 이후 |
|---|---|
| `SIGHUP` `SIGINT` `SIGQUIT` `SIGPIPE` `SIGTERM` `SIGABRT` `SIGBUS` `SIGFPE` `SIGILL` `SIGSEGV` | 프로그램이 끝남 |
| `SIGTSTP`(`Ctrl-Z`) `SIGTTIN` `SIGTTOU` | 프로그램이 멈춤. `SIGCONT`로 재개하면 hand는 `Connected` 상태 |

---

### `Hand::disconnect()`

```cpp
void disconnect();
```

`Running` 상태이면 actuator의 stop을 확인(최대 1000 ms, 확인 대상은 [`stop()`](#handstop)과 같음)한 뒤 CAN 연결을
끊습니다. 직전 명령은 [`Idle`](types_command.md#idle)로 지워집니다.

**Throws**         ｜ E207 · E402 · E505<br>
**Preconditions**  ｜ 모든 상태. `Disconnected`이면 no-op<br>
**Postconditions** ｜ `Disconnected`<br>
**Notes**          ｜ stop을 확인하지 못해도 연결은 끊은 뒤 예외를 던집니다

---

### `Hand::clear_fault()`

```cpp
void clear_fault();
```

actuator 오류를 해제하고 `Connected` 상태로 돌아갑니다.

- `Faulted` 상태에서 호출: 다시 연결(최대 10초)한 뒤 actuator 오류를 해제(최대 1초). `homing_state` 필드는
  `NotRun`, 명령은 `Idle`이 됨
- `Connected` 상태에서 호출: 연결을 유지한 채 actuator 오류만 해제(최대 1초). `homing_state` 필드는 유지
- 실패: 호출한 상태로 남음. `Faulted` 상태이면 실패한 번호가 원인이 됨

**Throws**         ｜ E111 · E202 · E203 · E206 · E207 · E3xx · E401 · E501 · E506 · E601<br>
**Preconditions**  ｜ `Connected` · `Faulted`<br>
**Postconditions** ｜ `Connected`<br>
**Notes**          ｜ actuator safety policy가 허용하는 오류만 남으면 warning log를 남기고 예외 없이 `Connected` 상태로 돌아갑니다. 복구 순서는
[6.9.4 Faulted에서 복구](../06_cpp_usage_guide.md#94-faulted에서-복구)에 있습니다

---

### `Hand::run()`

```cpp
void run();
```

actuator를 enable하고 제어를 시작합니다. [`auto_home`](types_config.md#handconfig)`=true`이고
[`homing_state`](types_state.md#enum-homingstate)가 `Succeeded`가 아니면 [`home()`](#handhome)과 같은 homing부터
합니다.

- 성공: [`disabled_actuators`](types_config.md#handconfig) 필드의 actuator와 오류를 보고한 actuator를 뺀 나머지가
  모두 enable됨(최대 4000 ms). 첫 명령이 올 때까지 enable한 순간의 측정 위치를 유지
- 시작 검사: tactile 프레임 끊김(tactile safety policy가 `Safe`·`StrictSafe`일 때), 데이터를 보내지 않은 actuator,
  actuator safety policy가 허용하지 않는 actuator 오류. 하나라도 있으면 아무것도 바꾸지 않고 거부
- 실패: 명령은 `Idle`, lifecycle은 `Connected`. stop을 확인하지 못하면 `Faulted`

**Throws**         ｜ E104 · E202 · E203 · E207 · E402 · E403 · E501 · E502 · E503 · E504(`auto_home`일 때) · E505<br>
**Preconditions**  ｜ `Connected` · `Running`(no-op)<br>
**Postconditions** ｜ `Running`

---

### `Hand::stop()`

```cpp
void stop();
```

stop을 요청하고, [`disabled_actuators`](types_config.md#handconfig) 필드의 actuator와 오류를 보고한 actuator를 뺀
나머지가 stop 상태에 도달한 것을 확인한 뒤 `Connected` 상태로 돌아갑니다. 직전 명령은
[`Idle`](types_command.md#idle)로 지워집니다.

**Throws**         ｜ E202 · E207 · E402 · E505<br>
**Preconditions**  ｜ `Connected`(no-op) · `Running`<br>
**Postconditions** ｜ `Connected`<br>
**Notes**          ｜ 1000 ms 안에 확인하지 못하면 `Faulted` 상태가 되고, actuator가 마지막 명령을 유지하고 있을 수
있습니다

---

### `Hand::home()`

```cpp
void home();
```

homing을 시작하고 끝날 때까지 기다립니다.

- 시작 검사: [`run()`](#handrun)과 같음
- 성공: 모든 actuator가 encoder count `1000`을 유지
- 실패: `homing_state` 필드는 `Failed`, 명령은 `Idle`, lifecycle은 `Connected`

**Throws**         ｜ E104 · E202 · E203 · E207 · E402 · E403 · E501 · E502 · E504 · E505<br>
**Preconditions**  ｜ `Connected` · `Running`<br>
**Postconditions** ｜ `Running`, `homing_state = Succeeded`<br>
**Notes**          ｜ finger가 hard stop까지 움직입니다. 주의 사항은 [6.3 Homing](../06_cpp_usage_guide.md#3-homing)에
있습니다

---

### `Hand::set_command()`

```cpp
bool set_command(const Idle& command) noexcept;
bool set_command(const JointPositionCommand& command) noexcept;
bool set_command(const JointImpedanceCommand& command) noexcept;
bool set_command(const ActuatorPositionCommand& command) noexcept;
bool set_command(const ActuatorEffortCommand& command) noexcept;
```

인자 type으로 controller가 정해집니다. 받아들인 명령은 다음 cycle부터 사용되고, `set_command()`가 다음 명령을
받아들일 때까지 유지됩니다. joint 명령은 동작 범위 안으로 자동 투영됩니다([12. Joint 동작 범위](../12_workspace_limits.md)).
길이와 값의 검사 조건은 [검사](types_command.md#검사)에 있습니다.

**Parameters**     ｜ `command`: 명령 5종 중 하나<br>
**Returns**        ｜ 명령을 받아들이면 `true`, 거부하면 `false`. 거부 번호는 E109(`Idle`은 제외) · E112(`Idle`은 제외) ·
E202 · E204 · E205(`Idle`은 제외) · E207 · E901 · `Faulted` 상태로 만든 사건의 번호<br>
**Preconditions**  ｜ `Running` 상태이고 `homing_state` 필드가 `Succeeded`. [`Idle`](types_command.md#idle)은 `Running` 상태만 필요합니다<br>
**Notes**          ｜ 거부하면 직전 명령이 계속 나가고 사유가 SDK log에 남습니다. `true`는 명령을 받아들였다는 뜻이고
finger가 목표에 도달했다는 뜻은 아닙니다

---

### `Hand::get_command_mode()`

```cpp
[[nodiscard]] CommandMode get_command_mode() const;
```

마지막으로 받은 명령의 mode를 반환합니다. SDK가 넣은 명령(`run()` 뒤의 위치 유지, `stop()`이 지운 `Idle` 등)도
포함합니다.

**Returns**        ｜ [`CommandMode`](types_command.md#enum-commandmode)<br>
**Throws**         ｜ E207

---

### `Hand::set_max_effort()`

```cpp
bool set_max_effort(double limit) noexcept;
bool set_max_effort(const std::vector<double>& limit) noexcept;
```

actuator 전류 상한을 정합니다. `double`은 전체 공통, vector는 actuator별입니다.

**Parameters**     ｜ `limit`: 정격 전류의 0.1% 단위. `[0, 2000]` 밖의 값은 그 범위로 제한됩니다. vector의 길이는
[`actuator_count`](types_description.md#handdescription)<br>
**Returns**        ｜ 받아들이면 `true`, 거부하면 `false`. 거부 번호는 E105(NaN·Inf) · E109(vector 길이가 `actuator_count`와
다름) · E207 · E901<br>
**Notes**          ｜ 거부하면 기존 상한을 유지하고 사유를 SDK log에 남깁니다. lifecycle과 무관하게 호출할 수 있고,
[`clear_fault()`](#handclear_fault)와
[`disconnect()`](#handdisconnect) 뒤에도 유지됩니다

---

### `Hand::get_max_effort()`

```cpp
[[nodiscard]] std::vector<double> get_max_effort() const;
```

적용 중인 actuator 전류 상한을 반환합니다.

**Returns**        ｜ actuator별 상한(정격 전류의 0.1%), 길이 [`actuator_count`](types_description.md#handdescription).
설정하지 않았으면 모두 `1000`<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ lifecycle과 무관하게 호출할 수 있습니다

---

### `Hand::set_controller_config()`

```cpp
bool set_controller_config(const JointPositionConfig& config) noexcept;
bool set_controller_config(const JointImpedanceConfig& config) noexcept;
```

joint position controller의 filter나 joint impedance controller의 gain을 정합니다. 새 설정은 다음 cycle부터
적용됩니다.

**Parameters**     ｜ `config`: [`JointPositionConfig`](types_config.md#jointpositionconfig)나
[`JointImpedanceConfig`](types_config.md#jointimpedanceconfig)<br>
**Returns**        ｜ 받아들이면 `true`, 거부하면 `false`. 거부 번호는 E106 · E107 · E108(필드가 non-finite이거나 허용
범위 밖) · E109(`stiffness` 길이가 [`active_joint_count`](types_description.md#handdescription)와 다름) · E207 · E901<br>
**Notes**          ｜ lifecycle과 무관하게 호출할 수 있습니다. 거부하면 기존 설정을 유지하고 사유를 SDK log에 남깁니다.
넘기지 않은 controller의 설정은 바뀌지 않습니다

---

### `Hand::get_joint_position_config()`

```cpp
[[nodiscard]] JointPositionConfig get_joint_position_config() const;
```

적용 중인 joint position 설정을 반환합니다.

**Returns**        ｜ [`JointPositionConfig`](types_config.md#jointpositionconfig). 설정하지 않았으면 기본값<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ lifecycle과 무관하게 호출할 수 있습니다

---

### `Hand::get_joint_impedance_config()`

```cpp
[[nodiscard]] JointImpedanceConfig get_joint_impedance_config() const;
```

적용 중인 joint impedance 설정을 반환합니다.

**Returns**        ｜ [`JointImpedanceConfig`](types_config.md#jointimpedanceconfig). 설정하지 않았으면 기본값<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ lifecycle과 무관하게 호출할 수 있습니다

---

### `Hand::set_tactile_bias()`

```cpp
bool set_tactile_bias() noexcept;
```

tactile bias 설정을 요청하고 바로 반환합니다. 다음 cycle의 raw 값이 bias가 되고, 그 cycle부터
[`HandState`](types_state.md#handstate)의 `tactile` 필드는 raw 값에서 bias를 뺀 값(음수 가능)입니다. 적용된 cycle은
log에 `tactile bias set` 줄로 남습니다.

**Returns**        ｜ 요청을 받아들이면 `true`, 거부하면 `false`. 거부 번호는 E202 · E207 · E901 · `Faulted` 상태로 만든 사건의
번호<br>
**Preconditions**  ｜ `Connected` · `Running`<br>
**Notes**          ｜ 거부하면 설정된 bias를 바꾸지 않고 사유를 SDK log에 남깁니다. 접촉이 없을 때 호출하십시오. bias는
[`reset_tactile_bias()`](#handreset_tactile_bias)까지 유지되고 [`clear_fault()`](#handclear_fault)·
[`disconnect()`](#handdisconnect) 뒤에도 남습니다

---

### `Hand::reset_tactile_bias()`

```cpp
bool reset_tactile_bias() noexcept;
```

bias를 `0`으로 되돌리도록 요청하고 바로 반환합니다. 다음 cycle부터 [`HandState`](types_state.md#handstate)의
`tactile` 필드는 raw 값이고, log에 `tactile bias reset` 줄이 남습니다.

**Returns**        ｜ 요청을 받아들이면 `true`, 거부하면 `false`. 거부 번호는 E202 · E207 · E901 · `Faulted` 상태로 만든 사건의
번호<br>
**Preconditions**  ｜ `Connected` · `Running`<br>
**Notes**          ｜ 거부하면 설정된 bias를 바꾸지 않고 사유를 SDK log에 남깁니다

---

### `Hand::get_tactile_bias()`

```cpp
[[nodiscard]] TactileState get_tactile_bias() const;
```

[`set_tactile_bias()`](#handset_tactile_bias)로 설정한 tactile bias를 반환합니다.

**Returns**        ｜ [`TactileState`](types_state.md#tactilestate). 설정하지 않았거나 reset 뒤에는 모두 `0`<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ lifecycle과 무관하게 호출할 수 있습니다

---

### `Hand::get_lifecycle()`

```cpp
[[nodiscard]] HandLifecycle get_lifecycle() const;
```

로봇 핸드가 실제로 도달한 lifecycle을 반환합니다. [`get_diagnostics()`](#handget_diagnostics)의 `lifecycle`
필드와 같은 값입니다.

**Returns**        ｜ [`HandLifecycle`](types_state.md#enum-handlifecycle)<br>
**Throws**         ｜ E207

---

### `Hand::get_state()`

```cpp
void get_state(HandState& out) const;
```

로봇 핸드에서 읽은 최신 값을 `out` 인자에 씁니다. `out` 인자는 `HandState state(hand.get_description());`처럼
만들어 넘깁니다.

**Parameters**     ｜ `out`: 값을 받을 [`HandState`](types_state.md#handstate)<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ 한 번 호출로 얻은 값은 모두 같은 cycle의 값이고, `get_diagnostics()`로 읽은 값과는 다른 cycle일
수 있습니다. `Faulted` 상태에서는 제어·통신 루프가 멈춘 때의 값으로 고정됩니다

---

### `Hand::get_diagnostics()`

```cpp
void get_diagnostics(Diagnostics& out) const;
```

통신, 제어·통신 루프, actuator의 최신 상태를 `out` 인자에 씁니다. `out` 인자는
`Diagnostics diagnostics(hand.get_description());`처럼 만들어 넘깁니다.

**Parameters**     ｜ `out`: 값을 받을 [`Diagnostics`](types_diagnostics.md#diagnostics)<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ `lifecycle`·`error_code`·`homing_state`·`rejected_command_count` 필드와 `actuator_health`의 `issue`
필드는 호출한 순간의 값, 나머지 필드는 마지막 cycle의 값입니다

---

### `Hand::get_hand_info()`

```cpp
[[nodiscard]] HandInfo get_hand_info() const;
```

로봇 핸드가 연결할 때 알려 준 정보를 반환합니다.

**Returns**        ｜ [`HandInfo`](types_description.md#handinfo)<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ 이 버전의 로봇 핸드는 정보를 알려 주지 않으므로 모든 필드가 비어 있습니다

---

### `Hand::get_description()`

```cpp
[[nodiscard]] const HandDescription& get_description() const;
```

이 hand의 모델이 정하는 배열 길이·이름·순서를 반환합니다. 모델은 [`HandConfig`](types_config.md#handconfig)의
`hand_model` 필드로 정해지므로 [`connect()`](#handconnect) 전에도 호출할 수 있습니다.

**Returns**        ｜ [`HandDescription`](types_description.md#handdescription)의 참조. 프로그램이 끝날 때까지 유효<br>
**Throws**         ｜ 없음<br>
**Notes**          ｜ 파기된 handle에서도 같은 값을 반환합니다
