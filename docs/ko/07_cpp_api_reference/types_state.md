[← C++ API Reference](../07_cpp_api_reference.md) | [English](../../en/07_cpp_api_reference/types_state.md) | 한국어

# `types/state.hpp`

| 심볼 | 종류 | 설명 |
|---|---|---|
| [`HandLifecycle`](#handlifecycle-열거형) | 열거형 | [`Hand`](hand.md#hand-클래스) 클래스의 lifecycle 값 4개 |
| [`HomingState`](#homingstate-열거형) | 열거형 | 호밍 진행 상황 |
| [`SetpointMode`](#setpointmode-열거형) | 열거형 | 액추에이터에 송신한 값의 종류 |
| [`CommandSource`](#commandsource-열거형) | 열거형 | 이번 주기에 로봇 핸드를 제어하는 주체 |
| [`HandState`](#handstate-구조체) | 구조체 | [`get_state()`](hand.md#handget_state) 함수로 읽는 값 |
| [`ActuatorState`](#actuatorstate-구조체) | 구조체 | 액추에이터마다 위치·속도·전류 |
| [`JointState`](#jointstate-구조체) | 구조체 | 관절마다 각도·속도·추정 토크 |
| [`TactileState`](#tactilestate-클래스) | 클래스 | 촉각 센서의 raw 값 |
| [`Taxels`](#taxels-클래스) | 클래스 | 촉각 영역 하나의 값을 읽는 view |
| [`CommandedState`](#commandedstate-구조체) | 구조체 | 이번 주기의 명령과 액추에이터에 송신한 값 |

이 문서의 열거형 값은 바뀌지 않으며, 추가되는 값은 다음 번호를 사용합니다.

---

## `HandLifecycle` 열거형

```cpp
enum class HandLifecycle {
  Disconnected = 0,   // 로봇 핸드와 데이터 통신을 시작하지 않은 상태
  Connected    = 1,   // 데이터를 수신만 하고 송신하지 않는 상태(토크 없음)
  Running      = 2,   // 액추에이터 enable을 확인하고 제어 명령을 송신하는 상태
  Faulted      = 3,   // SDK가 오류로 통신과 제어를 멈춘 상태
};

constexpr const char* to_string(HandLifecycle lifecycle) noexcept;
```

현재 값은 [`Hand::get_lifecycle()`](hand.md#handget_lifecycle) 함수와 [`Diagnostics::lifecycle`](types_diagnostics.md#diagnostics-구조체)
필드로 읽습니다. 전이와 호출 규칙은 [6.2.2 상태 전이 호출](../06_cpp_usage_guide.md#22-상태-전이-호출)에 있습니다.

---

## `HomingState` 열거형

```cpp
enum class HomingState {
  NotRun     = 0,  // 호밍을 수행하지 않은 상태. connect() 직후, Faulted에서 clear_fault() 호출 뒤
  Succeeded  = 1,  // 호밍 완료. Running이면 set_command()가 명령을 허용
  InProgress = 2,  // 호밍 진행 중
  Failed     = 3,  // 호밍 실패
};

constexpr const char* to_string(HomingState state) noexcept;
```

[`Diagnostics::homing_state`](types_diagnostics.md#diagnostics-구조체) 필드로 읽습니다.

---

## `SetpointMode` 열거형

```cpp
enum class SetpointMode {
  None             = 0,  // 송신 값 없음. source가 Command가 아닌 주기
  ActuatorPosition = 1,  // 액추에이터 위치
  ActuatorEffort   = 2,  // 액추에이터 effort
};

constexpr const char* to_string(SetpointMode mode) noexcept;
```

[`CommandedState::setpoint_mode`](#commandedstate-구조체) 필드로 읽습니다.

---

## `CommandSource` 열거형

```cpp
enum class CommandSource {
  None     = 0,  // 송신 값 없음(Connected 상태, stop을 송신하지 않는 Faulted 상태)
  Command  = 1,  // set_command()에 전달한 명령
  Internal = 2,  // SDK 자체 동작: stop, 호밍, run() 뒤의 위치 유지
};

constexpr const char* to_string(CommandSource source) noexcept;
```

[`CommandedState::source`](#commandedstate-구조체) 필드로 읽습니다.

---

## `HandState` 구조체

### `HandState::HandState()`

```cpp
HandState() = default;
explicit HandState(const HandDescription& description);
```

`description` 인자가 있는 생성자는 배열의 길이를 `description` 인자의 개수 필드 값으로 맞춥니다.

### 멤버 변수

| 필드 | 타입 | 설명 |
|---|---|---|
| `timestamp` | `std::int64_t` | `get_state()` 함수가 읽은 주기의 시각 [ns, `CLOCK_REALTIME`] |
| `actuators` | [`ActuatorState`](#actuatorstate-구조체) | 액추에이터마다 위치·속도·전류 |
| `joints` | [`JointState`](#jointstate-구조체) | 관절마다 각도·속도·추정 토크 |
| `tactile` | [`TactileState`](#tactilestate-클래스) | 촉각 센서의 raw 값 |
| `commanded` | [`CommandedState`](#commandedstate-구조체) | 이번 주기의 명령과 액추에이터에 송신한 값 |

`timestamp` 필드는 `CLOCK_REALTIME` 기준 epoch 시각이며, 아직 읽은 주기가 없으면 `0`입니다.

---

## `ActuatorState` 구조체

| 필드 | 타입 | 단위 | 설명 |
|---|---|---|---|
| `position_count` | `std::vector<std::int32_t>` | 엔코더 카운트 | 액추에이터 위치 |
| `velocity_rpm` | `std::vector<std::int32_t>` | rpm | 액추에이터 속도 |
| `current_mA` | `std::vector<std::int16_t>` | mA | 액추에이터 전류 |

각 배열의 길이는 [`HandDescription`](types_description.md#handdescription-구조체) 구조체의 `actuator_count` 필드 값(16)이고, 순서는 `actuator_names` 필드를 따릅니다.

---

## `JointState` 구조체

| 필드 | 타입 | 단위 | 설명 |
|---|---|---|---|
| `position_rad` | `std::vector<double>` | rad | 관절 각도 |
| `velocity_rad_s` | `std::vector<double>` | rad/s | 관절 속도<br>수동 관절(passive joint)인 `joint4` 포함 |
| `effort_Nm` | `std::vector<double>` | N·m | 능동 관절(active joint)의 추정 토크<br>`joint4`: NaN |

각 배열의 길이는 [`HandDescription`](types_description.md#handdescription-구조체) 구조체의 `joint_count` 필드 값(21)이고, 순서는 `joint_names` 필드를 따릅니다.

`effort_Nm` 필드는 액추에이터 전류로 계산한 값입니다. 액추에이터의 손실과 마찰은 반영하지 않으므로 실제 관절
토크와 다를 수 있습니다.

---

## `TactileState` 클래스

```cpp
class TactileState {
 public:
  TactileState() = default;
  explicit TactileState(const HandDescription& description);

  Taxels operator[](TactileArea area) const&;
  Taxels operator[](Finger finger) const&;

  [[nodiscard]] std::size_t size() const noexcept;
  [[nodiscard]] const std::int32_t* begin() const& noexcept;
  [[nodiscard]] const std::int32_t* end() const& noexcept;
};
```

`TactileState` 객체의 값은 taxel마다 센서에서 수신한 raw 값이며, 단위와 정규화가 없습니다.
[`Hand::set_tactile_bias()`](hand.md#handset_tactile_bias) 함수로 bias를 설정하면 값은 taxel마다 raw 값에서 bias를 뺀 값이며,
음수일 수 있습니다. [`Hand::get_tactile_bias()`](hand.md#handget_tactile_bias) 함수도 bias를 `TactileState` 객체로
반환합니다.

`TactileState` 객체는 taxel 값을 [`HandDescription`](types_description.md#handdescription-구조체) 구조체의 `tactile_areas`
필드 순서로 저장하며, 값의 개수는 `taxel_count` 필드 값(143)입니다. 값은 촉각 영역을 하나씩 지정해 읽습니다.

| 읽는 것 | 코드 | 결과 |
|---|---|---|
| 영역 하나 | `state.tactile[ah2::TactileArea::Index]` | 지정한 영역의 [`Taxels`](#taxels-클래스) 객체 |
| 값 하나 | `state.tactile[ah2::TactileArea::Index][7]` | `std::int32_t` 값 |
| 모든 값 | `for (std::int32_t value : state.tactile)` | `tactile_areas` 필드 순서로 taxel마다 한 번 |
| 값 개수 | `state.tactile.size()` | `taxel_count` 필드의 값 |

모델에 없는 영역을 지정하면 빈 `Taxels` 객체를 반환합니다. 영역 안의 인덱스는
[1.3 촉각 센서](../01_specification.md#3-촉각-센서) 그림의 번호와 같습니다.

한 `HandState` 객체 안의 촉각 영역끼리는 최대 10 ms 다른 시점의 값일 수 있습니다.

---

## `Taxels` 클래스

```cpp
class Taxels {
 public:
  std::int32_t operator[](std::size_t index) const;

  [[nodiscard]] std::size_t size() const noexcept;
  [[nodiscard]] const std::int32_t* begin() const noexcept;
  [[nodiscard]] const std::int32_t* end() const noexcept;
};
```

[`TactileState`](#tactilestate-클래스) 객체에서 촉각 영역 하나의 값을 읽는 읽기 전용 view이며,
`TactileState::operator[]` 함수가 반환합니다.

| 멤버 | 결과 |
|---|---|
| `operator[]` | 영역 안 `index`번 taxel의 값<br>`index` 인자가 `size()` 함수의 반환값 이상인 경우: E110 예외 |
| `size()` | 영역의 taxel 개수<br>모델에 없는 영역: `0` |
| `begin()`·`end()` | 범위 for 문으로 영역의 taxel 값을 순서대로 한 번씩 읽는 반복자 |

`Taxels` 객체는 값을 복사하지 않고 `TactileState` 객체의 값을 가리킵니다. 다음 경우에는 `TactileState` 객체에서 앞서
반환된 `Taxels` 객체를 사용할 수 없습니다.

- `TactileState` 객체가 소멸한 경우
- `TactileState` 객체에 다른 값을 대입하거나 `TactileState` 객체를 이동한 경우
- [`Hand::get_state(HandState& out)`](hand.md#handget_state) 함수가 배열 길이를 바꾼 경우

---

## `CommandedState` 구조체

| 필드 | 타입 | 설명 |
|---|---|---|
| `command_mode` | [`CommandMode`](types_command.md#commandmode-열거형) | 명령 구조체의 종류 |
| `target` | `std::vector<double>` | 명령의 `target` 필드 값<br>관절 명령: 길이 `active_joint_count`, 능동 관절(active joint) 순서<br>액추에이터 명령: 길이 `actuator_count`, 액추에이터 순서<br>`Idle`: 길이 0 |
| `setpoint_mode` | [`SetpointMode`](#setpointmode-열거형) | `setpoint` 필드 값의 종류 |
| `setpoint` | `std::vector<double>` | SDK가 명령으로 계산해 액추에이터에 송신한 목표 값(액추에이터 위치나 effort)<br>길이: `actuator_count`<br>순서: 액추에이터 순서 |
| `source` | [`CommandSource`](#commandsource-열거형) | 이번 주기에 로봇 핸드를 제어하는 주체 |

길이 필드(`active_joint_count`·`actuator_count`)는 [`HandDescription`](types_description.md#handdescription-구조체)
구조체에 있습니다. `target`·`setpoint` 필드의 단위는 아래 표에 있습니다.

`source` 필드 값이 `Command`이면 명령의 종류에 따라 각 필드에 다음 값이 저장됩니다.

| 전달한 명령 | `command_mode` | `target` | `setpoint_mode` | `setpoint` |
|---|---|---|---|---|
| [`JointPositionCommand`](types_command.md#jointpositioncommand-구조체) | `JointPosition` | 동작 범위 안으로 투영한 능동 관절 각도[rad] | `ActuatorPosition` | 액추에이터 위치[엔코더 카운트] |
| [`JointImpedanceCommand`](types_command.md#jointimpedancecommand-구조체) | `JointImpedance` | 동작 범위 안으로 투영한 능동 관절 각도[rad] | `ActuatorEffort` | 액추에이터 effort[정격 전류의 0.1%] |
| [`ActuatorPositionCommand`](types_command.md#actuatorpositioncommand-구조체) | `ActuatorPosition` | 액추에이터 위치[엔코더 카운트] | `ActuatorPosition` | 액추에이터 위치[엔코더 카운트] |
| [`ActuatorEffortCommand`](types_command.md#actuatoreffortcommand-구조체) | `ActuatorEffort` | 액추에이터 effort[정격 전류의 0.1%] | `ActuatorEffort` | 액추에이터 effort[정격 전류의 0.1%] |
| [`Idle`](types_command.md#idle-구조체) | `Idle` | 빈 값 | `ActuatorEffort` | 모두 `0` |

`source` 필드 값이 `Command`가 아니면 `command_mode` 필드는 마지막 명령의 종류를 유지하고, `setpoint_mode` 필드는 `None`이며, `target`·`setpoint` 필드는 모두 NaN입니다.
