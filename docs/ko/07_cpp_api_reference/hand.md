[← C++ API Reference](../07_cpp_api_reference.md) | [English](../../en/07_cpp_api_reference/hand.md) | 한국어

# `hand/hand.hpp`

| 심볼 | 종류 | 설명 |
|---|---|---|
| [`Hand`](#hand) | class | 연결·제어·조회를 하는 handle |

---

## `Hand`

[`HandManager::create()`](hand_manager.md#handmanagercreate)로 얻고
[`HandManager::destroy()`](hand_manager.md#handmanagerdestroy)로 파기합니다.

- 복사할 수 없고 이동만 할 수 있습니다. 다른 함수에는 참조로 넘기십시오.
- 실패하면 [`Exception`](types_error.md#exception--stdruntime_error)을 던집니다. **Throws** 줄의 번호별 원인과
  조치는 [오류 메시지](../13_error_messages.md)에 있습니다.
- 파기된 handle에서 호출하면 [`get_description()`](#handget_description)을 뺀 모든 메서드가 E207을 던집니다.
- 상태 전이 함수가 허용되는 상태는 [6.2.2 상태 전이 호출](../06_cpp_usage_guide.md#22-상태-전이-호출)에 있습니다.
- `Faulted`에서는 [`clear_fault()`](#handclear_fault)·[`disconnect()`](#handdisconnect)만 허용됩니다. 다른 상태
  전이 함수와 명령·tactile 함수는 `Faulted` 상태로 만든 사건의 번호로 거부됩니다.

| 그룹 | 멤버 | 설명 |
|---|---|---|
| Connection | [`connect()`](#handconnect) | CAN에 연결하고 수신 시작 |
| | [`disconnect()`](#handdisconnect) | 필요하면 quick stop한 뒤 연결 끊음 |
| | [`clear_fault()`](#handclear_fault) | actuator 오류를 해제하고 `Connected`로 |
| Operation | [`run()`](#handrun) | actuator enable을 확인하고 제어 시작 |
| | [`stop()`](#handstop) | actuator quick stop을 확인하고 `Connected`로 |
| | [`home()`](#handhome) | homing, 완료까지 대기 |
| 명령 | [`set_command()`](#handset_command) | 명령을 latch하고 controller 선택 |
| | [`get_command_mode()`](#handget_command_mode) | 마지막으로 latch한 명령의 mode |
| Config | [`set_max_effort()`](#handset_max_effort) | actuator 전류 상한 |
| | [`get_max_effort()`](#handget_max_effort) | 적용 중인 전류 상한 |
| | [`set_controller_config()`](#handset_controller_config) | joint position filter나 joint impedance gain |
| | [`get_joint_position_config()`](#handget_joint_position_config) | 적용 중인 joint position 설정 |
| | [`get_joint_impedance_config()`](#handget_joint_impedance_config) | 적용 중인 joint impedance 설정 |
| Tactile | [`set_tactile_bias()`](#handset_tactile_bias) | 지금 tactile 값을 `0`으로 |
| | [`reset_tactile_bias()`](#handreset_tactile_bias) | tactile을 raw 값으로 되돌림 |
| | [`get_tactile_bias()`](#handget_tactile_bias) | 지금 빼고 있는 bias |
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

CAN에 연결하고 로봇 핸드의 프레임을 기다립니다. 아무것도 보내지 않으므로 토크는 걸리지 않습니다.

- 기다리는 프레임: [`connection_mode`](types_config.md#handconfig)가 쓰는 프레임 전부. 기본값은 actuator 프레임
  4개와 tactile 프레임 8개
- 대기: 최대 10초, 1초마다 info log
- 연결 뒤 1초: 이 동안 호출한 [`run()`](#handrun)·[`home()`](#handhome)·[`clear_fault()`](#handclear_fault)는
  1초가 지날 때까지 기다림

**Throws**         ｜ E201 · E203 · E207 · E3xx · E401 · E601<br>
**Preconditions**  ｜ `Disconnected` · `Connected`(no-op)<br>
**Postconditions** ｜ `Connected`<br>
**Notes**          ｜ 애플리케이션이 기본 동작으로 둔 signal에 SDK가 처리기를
설치합니다([6.9.5 프로그램이 끝날 때](../06_cpp_usage_guide.md#95-프로그램이-끝날-때))

---

### `Hand::disconnect()`

```cpp
void disconnect();
```

필요하면 quick stop을 확인한 뒤 CAN 연결을 끊습니다. 직전 명령은 [`Idle`](types_command.md#idle)로 지워집니다.

- `Running` 상태이거나 정지를 확인하는 중: quick stop 확인(최대 1000 ms) → 연결 끊음
- `Faulted`: 아무것도 보내지 않고 연결 끊음

**Throws**         ｜ E207 · E402 · E505<br>
**Preconditions**  ｜ 모든 상태. `Disconnected`이면 no-op<br>
**Postconditions** ｜ `Disconnected`<br>
**Notes**          ｜ quick stop을 확인하지 못해도 연결은 끊은 뒤 예외를 던집니다. 다른 스레드에서 기다리던
[`run()`](#handrun)·[`home()`](#handhome)·[`connect()`](#handconnect)는 E203으로 끝납니다

---

### `Hand::clear_fault()`

```cpp
void clear_fault();
```

actuator 오류를 해제하고 `Connected`로 돌아갑니다. 호출한 상태에 따라 거치는 단계가 다릅니다.

- `Faulted` 상태에서 호출: 연결 종료 → 재연결(최대 10초) → `error_code`·`issue` 지움, `homing_state` `NotRun`,
  명령 [`Idle`](types_command.md#idle) → 1초 대기 → actuator 오류 해제(최대 1초) → `Connected`
- `Connected` 상태에서 호출: `issue` 지움 → 연결 뒤 1초 안이면 대기 → actuator 오류 해제(최대 1초) → `Connected`
- 실패: `Connected` 상태에서 호출했으면 `Connected`, `Faulted` 상태에서 호출했으면 실패한 번호를 원인으로 `Faulted`

**Throws**         ｜ E202 · E203 · E206 · E207 · E3xx · E401 · E501 · E506 · E601<br>
**Preconditions**  ｜ `Connected` · `Faulted`<br>
**Postconditions** ｜ `Connected`<br>
**Notes**          ｜ hand safety policy가 허용하는 오류만 남으면 warning log를 남기고 성공합니다. `Faulted` 상태에서
성공한 뒤에는 [`run()`](#handrun)과 [`home()`](#handhome)이 다시
필요합니다([6.9.4 Faulted에서 복구](../06_cpp_usage_guide.md#94-faulted에서-복구))

---

### `Hand::run()`

```cpp
void run();
```

actuator를 enable하고 제어를 시작합니다. [`auto_home`](types_config.md#handconfig)`=true`이고
[`homing_state`](types_state.md#enum-homingstate)가 `Succeeded`가 아니면 [`home()`](#handhome)과 같은 homing부터
합니다.

- 순서: 연결 뒤 1초 대기 → 시작 검사 → enable 확인(최대 4000 ms) → `Running`
- 시작 검사: tactile 프레임 끊김(E403), 데이터를 보내지 않은 actuator(E501), hand safety policy가 허용하지 않는
  actuator 오류(E502). 하나라도 있으면 아무것도 바꾸지 않고 거부
- 반환한 뒤: 첫 명령이 올 때까지 enable한 순간의 측정 위치를 유지
- 실패: 명령 `Idle` → quick stop 확인 → `Connected`. quick stop도 확인하지 못하면 `Faulted`(E402·E505)

**Throws**         ｜ E104 · E202 · E203 · E207 · E402 · E403 · E501 · E502 · E503 · E504(`auto_home`일 때) · E505<br>
**Preconditions**  ｜ `Connected` · `Running`(no-op)<br>
**Postconditions** ｜ `Running`<br>
**Notes**          ｜ E403은 tactile safety policy가 `Safe`·`StrictSafe`일 때만 검사합니다

---

### `Hand::stop()`

```cpp
void stop();
```

quick stop을 요청하고 확인한 뒤 `Connected` 상태로 돌아갑니다. 직전 명령은 [`Idle`](types_command.md#idle)로
지워집니다.

**Throws**         ｜ E202 · E207 · E402 · E505<br>
**Preconditions**  ｜ `Connected`(no-op) · `Running`<br>
**Postconditions** ｜ `Connected`<br>
**Notes**          ｜ 1000 ms 안에 확인하지 못하면 `Faulted` 상태가 되고, actuator가 마지막 명령을 유지하고 있을 수
있습니다. 다른 스레드에서 기다리던 [`run()`](#handrun)·[`home()`](#handhome)은 E203으로 끝납니다

---

### `Hand::home()`

```cpp
void home();
```

homing을 시작하고 끝날 때까지 기다립니다. enable을 안에서 하므로 [`run()`](#handrun)을 먼저 호출할 필요가
없습니다.

- 시작 검사: `run()`과 같음. [`disabled_actuators`](types_config.md#handconfig)에 넣지 않은 actuator는 모두
  enable되어야 함
- 성공: 모든 actuator가 encoder count `1000`을 유지
- 실패: `homing_state` `Failed` → 명령 `Idle` → quick stop 확인 → `Connected`

**Throws**         ｜ E104 · E202 · E203 · E207 · E402 · E403 · E501 · E502 · E504 · E505<br>
**Preconditions**  ｜ `Connected` · `Running`<br>
**Postconditions** ｜ `Running`, `homing_state = Succeeded`<br>
**Notes**          ｜ finger가 hard stop까지 움직입니다. 주의 사항은 [6.3 Homing](../06_cpp_usage_guide.md#3-homing)에
있습니다

---

### `Hand::set_command()`

```cpp
void set_command(const Idle& command);
void set_command(const JointPositionCommand& command);
void set_command(const JointImpedanceCommand& command);
void set_command(const ActuatorPositionCommand& command);
void set_command(const ActuatorEffortCommand& command);
```

인자 type으로 controller가 정해지고, 명령은 다음 호출까지 유지됩니다.

- `target` 길이: joint 명령은 [`active_joint_count`](types_description.md#handdescription), actuator 명령은
  `actuator_count`. 다르면 lifecycle과 무관하게 E109를 던지고 직전 명령 유지
- joint 명령: 동작 범위 안으로 자동 투영([Joint 동작 범위](../12_workspace_limits.md))
- 위치 명령: actuator에 보내는 encoder count는 `1000`보다 작아지지 않음
- 잘못된 값: 예외 없이 버리고 직전 명령 유지. 조건은 [검사](types_command.md#검사)

**Parameters**     ｜ `command`: 명령 5종 중 하나<br>
**Throws**         ｜ E109(`Idle`은 제외) · E202 · E204 · E205(`Idle`은 제외) · E207<br>
**Preconditions**  ｜ `Running` 상태이고 `homing_state` 필드가 `Succeeded`. [`Idle`](types_command.md#idle)은 `Running` 상태이면 됩니다<br>
**Notes**          ｜ 값이 잘못돼 버린 명령은 `Diagnostics::rejected_command_count`로 셉니다. E109로 거부한 명령은
세지 않습니다

---

### `Hand::get_command_mode()`

```cpp
[[nodiscard]] CommandMode get_command_mode() const;
```

마지막으로 latch한 명령의 mode를 반환합니다. SDK가 넣은 명령(`run()` 뒤의 위치 유지, `stop()`이 지운 `Idle` 등)도
포함합니다.

**Returns**        ｜ [`CommandMode`](types_command.md#enum-commandmode)<br>
**Throws**         ｜ E207

---

### `Hand::set_max_effort()`

```cpp
void set_max_effort(double limit);
void set_max_effort(const std::vector<double>& limit);
```

actuator 전류 상한을 정합니다. `double`은 전체 공통, vector는 actuator별입니다.

**Parameters**     ｜ `limit`: 정격 전류의 0.1% 단위. `[0, 2000]` 밖은 잘립니다. vector는
[`actuator_count`](types_description.md#handdescription)개<br>
**Throws**         ｜ E105(NaN·Inf) · E109(vector 길이가 `actuator_count`와 다름) · E207<br>
**Notes**          ｜ lifecycle과 무관하게 호출할 수 있고, [`clear_fault()`](#handclear_fault)와
[`disconnect()`](#handdisconnect)를 지나도 유지됩니다

---

### `Hand::get_max_effort()`

```cpp
[[nodiscard]] std::vector<double> get_max_effort() const;
```

제어·통신 루프가 다음 cycle부터 쓰는 actuator 전류 상한을 반환합니다.

**Returns**        ｜ actuator별 상한 [`actuator_count`](types_description.md#handdescription)개(정격 전류의 0.1%).
설정하지 않았으면 모두 `1000`<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ lifecycle과 무관하게 호출할 수 있습니다

---

### `Hand::set_controller_config()`

```cpp
void set_controller_config(const JointPositionConfig& config);
void set_controller_config(const JointImpedanceConfig& config);
```

joint position controller의 filter나 joint impedance controller의 gain을 정합니다. 다음 cycle부터 적용됩니다.

**Parameters**     ｜ `config`: [`JointPositionConfig`](types_config.md#jointpositionconfig)나
[`JointImpedanceConfig`](types_config.md#jointimpedanceconfig)<br>
**Throws**         ｜ E106 · E107 · E108(필드가 non-finite이거나 허용 범위 밖) · E109(`stiffness` 길이가
[`active_joint_count`](types_description.md#handdescription)와 다름) · E207<br>
**Notes**          ｜ lifecycle과 무관하게 호출할 수 있습니다. 실패하면 기존 설정을 유지하고, 넘기지 않은 쪽의
설정은 바뀌지 않습니다

---

### `Hand::get_joint_position_config()`

```cpp
[[nodiscard]] JointPositionConfig get_joint_position_config() const;
```

제어·통신 루프가 다음 cycle부터 쓰는 joint position 설정을 반환합니다.

**Returns**        ｜ [`JointPositionConfig`](types_config.md#jointpositionconfig). 설정하지 않았으면 기본값<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ lifecycle과 무관하게 호출할 수 있습니다

---

### `Hand::get_joint_impedance_config()`

```cpp
[[nodiscard]] JointImpedanceConfig get_joint_impedance_config() const;
```

제어·통신 루프가 다음 cycle부터 쓰는 joint impedance 설정을 반환합니다.

**Returns**        ｜ [`JointImpedanceConfig`](types_config.md#jointimpedanceconfig). 설정하지 않았으면 기본값<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ lifecycle과 무관하게 호출할 수 있습니다

---

### `Hand::set_tactile_bias()`

```cpp
void set_tactile_bias();
```

지금 tactile 값을 bias로 설정하도록 요청하고 바로 반환합니다.

- 다음 cycle의 raw 값이 bias가 되고, 그 cycle부터 [`HandState`](types_state.md#handstate)의 `tactile` 필드는
  raw 값에서 bias를 뺀 값(음수 가능)
- 적용된 cycle은 log에 `tactile bias set` 줄로 남음

**Throws**         ｜ E202 · E207<br>
**Preconditions**  ｜ `Connected` · `Running`<br>
**Notes**          ｜ 접촉이 없을 때 호출하십시오. bias는 [`reset_tactile_bias()`](#handreset_tactile_bias)까지
유지되고 [`clear_fault()`](#handclear_fault)·[`disconnect()`](#handdisconnect) 뒤에도 남습니다

---

### `Hand::reset_tactile_bias()`

```cpp
void reset_tactile_bias();
```

bias를 `0`으로 되돌리도록 요청하고 바로 반환합니다. 다음 cycle부터 [`HandState`](types_state.md#handstate)의
`tactile` 필드는 raw 값이고, log에 `tactile bias reset` 줄이 남습니다.

**Throws**         ｜ E202 · E207<br>
**Preconditions**  ｜ `Connected` · `Running`

---

### `Hand::get_tactile_bias()`

```cpp
[[nodiscard]] TactileState get_tactile_bias() const;
```

[`set_tactile_bias()`](#handset_tactile_bias)로 설정해 지금 빼고 있는 값을 반환합니다.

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
**Throws**         ｜ E207<br>
**Notes**          ｜ 요청한 상태가 아니라 관측된 상태입니다. 예를 들어 `run()`이 enable을 확인하기 전에는
`Connected` 상태입니다

---

### `Hand::get_state()`

```cpp
[[nodiscard]] HandState get_state() const;
void get_state(HandState& out) const;
```

로봇 핸드에서 읽은 최신 값을 반환합니다. `out` 인자를 받는 형태는 같은 값을 `out` 인자에 씁니다.

- `out` 인자가 이 hand의 배열 길이를 가짐: 기존 저장 공간에 복사하고 메모리를 할당하지 않음
- `out` 인자를 기본 생성했거나 다른 모델로 만듦: 첫 호출이 배열 길이를 맞춤
- 첫 호출부터 할당하지 않으려면: `HandState state(hand.get_description());`처럼 만든 `state` 변수를 넘김

**Parameters**     ｜ `out`: 값을 받을 [`HandState`](types_state.md#handstate)<br>
**Returns**        ｜ `HandState`(값을 반환하는 형태)<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ 한 번 호출로 얻은 값은 같은 cycle의 값이고, [`get_diagnostics()`](#handget_diagnostics)와는
따로 읽습니다. `Faulted` 상태에서는 제어·통신 루프가 멈춘 때의 값으로 고정됩니다

---

### `Hand::get_diagnostics()`

```cpp
[[nodiscard]] Diagnostics get_diagnostics() const;
void get_diagnostics(Diagnostics& out) const;
```

통신, 제어·통신 루프, actuator의 최신 상태를 반환합니다. `out` 인자를 받는 형태는 같은 값을 `out` 인자에
씁니다.

- `out` 인자가 이 hand의 배열 길이를 가짐: 기존 저장 공간에 복사하고 메모리를 할당하지 않음
- `out` 인자를 기본 생성했거나 다른 모델로 만듦: 첫 호출이 배열 길이를 맞춤
- 첫 호출부터 할당하지 않으려면: `Diagnostics diagnostics(hand.get_description());`처럼 만든 `diagnostics` 변수를
  넘김

**Parameters**     ｜ `out`: 값을 받을 [`Diagnostics`](types_diagnostics.md#diagnostics)<br>
**Returns**        ｜ `Diagnostics`(값을 반환하는 형태)<br>
**Throws**         ｜ E207<br>
**Notes**          ｜ `lifecycle`·`error_code`·`homing_state`·`rejected_command_count`·`issue`는 호출한 순간의 값,
나머지는 마지막 cycle의 값입니다. `Faulted` 상태에서는 제어·통신 루프가 멈춘 때의 값으로 고정됩니다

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
**Notes**          ｜ lifecycle과 무관하게 호출할 수 있고, 파기된 handle에서도 같은 값을 반환합니다. free function
[`get_description()`](types_description.md#get_description)이 같은 모델에 반환하는 객체와 같습니다
