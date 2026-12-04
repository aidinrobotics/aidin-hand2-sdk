[← C++ API Reference](../07_cpp_api_reference.md) | [English](../../en/07_cpp_api_reference/types_state.md) | 한국어

# `types/state.hpp`

| 심볼 | 종류 | 설명 |
|---|---|---|
| [`HandLifecycle`](#enum-handlifecycle) | enum | [`Hand`](hand.md#hand)의 상태 4개 |
| [`HomingState`](#enum-homingstate) | enum | 원점 상태 |
| [`SetpointMode`](#enum-setpointmode) | enum | actuator에 보낸 값의 종류 |
| [`CommandSource`](#enum-commandsource) | enum | 이번 cycle의 제어 주체 |
| [`HandState`](#handstate) | struct | [`get_state()`](hand.md#handget_state)가 반환하는 값 |
| [`ActuatorState`](#actuatorstate) | struct | actuator마다 위치·속도·전류 |
| [`JointState`](#jointstate) | struct | joint마다 각도·속도·추정 토크 |
| [`TactileState`](#tactilestate) | class | tactile 센서의 raw 값 |
| [`Taxels`](#taxels) | class | tactile 영역 하나의 값을 읽는 view |
| [`CommandedState`](#commandedstate) | struct | 이번 cycle의 명령과 actuator에 보낸 값 |

이 문서의 enum 값은 바뀌지 않으며, 값이 추가되면 다음 번호를 씁니다.

---

## enum `HandLifecycle`

```cpp
enum class HandLifecycle {
  Disconnected = 0,   // CAN에 연결하지 않은 상태
  Connected    = 1,   // 프레임을 받고 있으나 아무것도 보내지 않아 토크가 없는 상태
  Running      = 2,   // actuator enable을 확인하고 제어 중
  Faulted      = 3,   // SDK가 오류를 잡아 멈춘 상태
};

constexpr const char* to_string(HandLifecycle lifecycle) noexcept;
```

[`Hand::get_lifecycle()`](hand.md#handget_lifecycle)과 [`Diagnostics::lifecycle`](types_diagnostics.md#diagnostics)은
요청한 값이 아니라 관측된 값입니다. [`stop()`](hand.md#handstop)은 quick stop이 확인되면 `Connected` 상태로
돌아갑니다. `Faulted` 상태는 [`clear_fault()`](hand.md#handclear_fault)나 [`disconnect()`](hand.md#handdisconnect)로만
나갈 수 있습니다. 전이와 호출 규칙은 [6.2.2 상태 전이 호출](../06_cpp_usage_guide.md#22-상태-전이-호출)에 있습니다.

---

## enum `HomingState`

```cpp
enum class HomingState {
  NotRun     = 0,  // 아직 안 함. connect() 직후, Faulted에서 clear_fault()를 지난 뒤
  Succeeded  = 1,  // 원점 확정. Succeeded에서만 Idle이 아닌 명령이 통과
  InProgress = 2,  // 진행 중
  Failed     = 3,  // 실패
};

constexpr const char* to_string(HomingState state) noexcept;
```

`Diagnostics::homing_state`로 읽습니다.

---

## enum `SetpointMode`

```cpp
enum class SetpointMode {
  None             = 0,  // 값 없음. 명령이 적용되지 않은 cycle
  ActuatorPosition = 1,  // actuator 위치
  ActuatorEffort   = 2,  // actuator effort
};

constexpr const char* to_string(SetpointMode mode) noexcept;
```

[`CommandedState::setpoint_mode`](#commandedstate) 필드로 읽습니다.

---

## enum `CommandSource`

```cpp
enum class CommandSource {
  None     = 0,  // 아무것도 보내지 않음. lifecycle이 Connected·Faulted
  Command  = 1,  // 받은 명령
  Internal = 2,  // SDK 자체 동작: quick stop, homing, run() 뒤의 위치 유지, homing 전 idle 유지
};

constexpr const char* to_string(CommandSource source) noexcept;
```

[`CommandedState::source`](#commandedstate) 필드로 읽습니다.

---

## `HandState`

| 필드 | 타입 | 설명 |
|---|---|---|
| `timestamp` | `std::int64_t` | 그 cycle의 시각 |
| `actuators` | [`ActuatorState`](#actuatorstate) | actuator마다 위치·속도·전류 |
| `joints` | [`JointState`](#jointstate) | joint마다 각도·속도·추정 토크 |
| `tactile` | [`TactileState`](#tactilestate) | tactile 센서의 raw 값 |
| `commanded` | [`CommandedState`](#commandedstate) | 이번 cycle의 명령과 actuator에 보낸 값 |

`timestamp` 필드는 `CLOCK_REALTIME` 기준 epoch ns이며, `0`이면 아직 값이 없다는 뜻입니다. rosbag이나
ROS `header.stamp`와 맞추는 용도이고, 주기 측정에는 [`Diagnostics`](types_diagnostics.md#diagnostics)의
`loop_health.period_ms` 필드를 사용하십시오.

### `HandState::HandState()`

```cpp
HandState() = default;
explicit HandState(const HandDescription& description);
```

`HandState(description)` 생성자는 배열을 `description` 인자가 나타내는 모델의 길이로 만듭니다. 이렇게 만든 객체를
[`Hand::get_state(HandState& out)`](hand.md#handget_state)에 넘기면 SDK는 명령의 종류가 바뀌어도 메모리를
할당하지 않고 값만 복사합니다. 기본 생성자로 만든 객체나 다른 모델의 객체를 넘기면 첫 `get_state(out)` 호출이
길이를 맞춥니다.

---

## `ActuatorState`

| 필드 | 타입 | 단위 | 설명 |
|---|---|---|---|
| `position_count` | `std::vector<std::int32_t>` | encoder count | actuator 위치 |
| `velocity_rpm` | `std::vector<std::int32_t>` | rpm | actuator 속도 |
| `current_mA` | `std::vector<std::int16_t>` | mA | actuator 전류 |

각 배열의 길이는 [`HandDescription`](types_description.md#handdescription)의 `actuator_count` 필드(Gen2·Gen2B는
16)이고, 순서는 `actuator_names` 필드를 따릅니다.

---

## `JointState`

| 필드 | 타입 | 단위 | 설명 |
|---|---|---|---|
| `position_rad` | `std::vector<double>` | rad | joint 각도 |
| `velocity_rad_s` | `std::vector<double>` | rad/s | joint 속도. passive joint4 포함 |
| `effort_Nm` | `std::vector<double>` | N·m | active joint의 추정 토크. joint4는 NaN |

각 배열의 길이는 [`HandDescription`](types_description.md#handdescription)의 `joint_count` 필드(Gen2·Gen2B는
21)이고, 순서는 `joint_names` 필드를 따릅니다.

`effort_Nm` 필드는 actuator 전류(`current_mA`)에서 모터 토크 상수를 고려하여 추정된 joint 토크입니다.
구동부의 손실과 마찰을 반영하지 않으므로 실제 joint 토크와 다를 수 있습니다. passive joint인 joint4에는
effort가 없어 NaN입니다.

---

## `TactileState`

```cpp
class TactileState {
 public:
  TactileState() = default;
  explicit TactileState(const HandDescription& description);

  Taxels operator[](TactileArea area) const&;
  Taxels operator[](Finger finger) const&;
  Taxels operator[](TactileArea area) const&& = delete;
  Taxels operator[](Finger finger) const&& = delete;

  [[nodiscard]] std::size_t size() const noexcept;
  [[nodiscard]] const std::int32_t* begin() const& noexcept;
  [[nodiscard]] const std::int32_t* end() const& noexcept;
  const std::int32_t* begin() const&& = delete;
  const std::int32_t* end() const&& = delete;
};
```

값은 센서의 raw 값이며 단위와 정규화가 없습니다. [`Hand::set_tactile_bias()`](hand.md#handset_tactile_bias)로
bias를 설정하면 값은 bias와의 차이이며 음수일 수 있습니다.
[`Hand::get_tactile_bias()`](hand.md#handget_tactile_bias)도 이 type으로 bias를 반환합니다.

`TactileState`는 [`HandDescription`](types_description.md#handdescription)의 `taxel_count` 필드만큼(Gen2·Gen2B는
143개) 값을 `tactile_areas` 필드 순서로 담습니다. 값은 tactile 영역 하나씩 골라 읽습니다.

| 읽는 것 | 코드 | 결과 |
|---|---|---|
| 영역 하나 | `state.tactile[ah2::TactileArea::Index]` | 그 영역의 [`Taxels`](#taxels) |
| finger의 영역 하나 | `state.tactile[ah2::Finger::Index]` | 같은 이름의 `TactileArea` 값으로 고른 것과 같은 `Taxels` |
| 값 하나 | `state.tactile[ah2::TactileArea::Index][7]` | `std::int32_t` 값 |
| 모든 값 | `for (std::int32_t value : state.tactile)` | `tactile_areas` 필드 순서로 taxel마다 한 번 |
| 값 개수 | `state.tactile.size()` | `taxel_count` 필드의 값 |

- 모델에 없는 영역을 고르면 빈 `Taxels`를 반환합니다. 빈 `Taxels`의 `size()` 함수는 `0`을 반환하고, 범위 for문은
  한 번도 실행되지 않습니다.
- 영역의 `size()` 이상인 인덱스로 읽으면 `Taxels`가 E110을 던집니다.
- 영역 안의 인덱스는 [1.3 Tactile 센서](../01_specification.md#3-tactile-센서) 그림의 번호와 같습니다.

다음은 모델이 가진 영역마다 이름과 값을 출력하는 예입니다.

```cpp
const ah2::HandDescription& description = hand.get_description();
const ah2::HandState state = hand.get_state();

for (ah2::TactileArea area : description.tactile_areas) {
  std::printf("%s", ah2::to_string(area));
  for (std::int32_t value : state.tactile[area]) {
    std::printf(" %d", value);
  }
  std::printf("\n");
}
```

`hand.get_state().tactile[ah2::TactileArea::Index][7]`처럼 임시 `HandState` 객체의 `tactile` 필드에서 영역을
고르는 코드는 컴파일되지 않습니다. `Taxels`는 값을 복사하지 않고 가리키는데, 임시 `HandState` 객체는 문장이 끝나면
소멸하기 때문입니다. `const ah2::HandState state = hand.get_state();`처럼 `HandState` 객체를 변수에 받은 뒤
읽으십시오.

tactile 보드가 각자 따로 값을 보내므로, 한 `HandState` 객체 안의 tactile 영역끼리는 최대 tactile 주기 하나(10 ms)만큼
다른 시점의 값일 수 있습니다. `HandState` 객체의 시각은 `timestamp` 필드 하나입니다.

---

## `Taxels`

```cpp
class Taxels {
 public:
  std::int32_t operator[](std::size_t index) const;

  [[nodiscard]] std::size_t size() const noexcept;
  [[nodiscard]] const std::int32_t* begin() const noexcept;
  [[nodiscard]] const std::int32_t* end() const noexcept;
};
```

[`TactileState`](#tactilestate)에서 tactile 영역 하나의 값을 읽는 읽기 전용 view입니다. `state.tactile[area]`가
반환하며, 사용자 코드에서 직접 만들 수 없습니다.

| 멤버 | 결과 |
|---|---|
| `operator[]` | 영역 안 `index`번 taxel의 값. `index` 인자가 `size()` 이상이면 E110 |
| `size()` | 영역의 taxel 개수. 모델에 없는 영역이면 `0` |
| `begin()`·`end()` | 범위 for문에서 영역의 taxel을 순서대로 한 번씩 읽음 |

`Taxels`는 값을 복사하지 않고 `TactileState`의 값을 가리킵니다. 그 `TactileState`가 소멸하거나, 다른 값이
대입되거나, 이동되거나, [`Hand::get_state(HandState& out)`](hand.md#handget_state) 호출이 길이를 바꾸면 그 전에
얻은 `Taxels`는 쓸 수 없습니다.

---

## `CommandedState`

| 필드 | 타입 | 설명 |
|---|---|---|
| `command_mode` | [`CommandMode`](types_command.md#enum-commandmode) | 마지막으로 받은 명령의 종류 |
| `target` | `std::vector<double>` | 마지막으로 받은 명령의 `target` |
| `setpoint_mode` | [`SetpointMode`](#enum-setpointmode) | `setpoint` 값의 종류 |
| `setpoint` | `std::vector<double>` | 명령을 변환해 actuator에 보낸 값(actuator 위치나 effort) |
| `source` | [`CommandSource`](#enum-commandsource) | 이번 cycle의 제어 주체 |

`target` 필드의 길이·단위·순서는 `command_mode` 필드를 따릅니다. joint 명령이면 active joint
`active_joint_count`개의 rad, actuator 명령이면 actuator `actuator_count`개의 encoder count 또는 정격 전류의
0.1%이고, `Idle`이면 비어 있습니다. `active_joint_count`·`actuator_count` 필드는
[`HandDescription`](types_description.md#handdescription)에 있습니다.
`setpoint` 필드는 actuator 순서로 `actuator_count`개이고, 단위는 `setpoint_mode` 필드를 따릅니다.
`ActuatorPosition`이면 encoder count, `ActuatorEffort`이면 정격 전류의 0.1%입니다.

`source` 값이 `Command`가 아니면 명령이 적용되지 않은 cycle입니다. 이때 `command_mode` 필드는 명령의 종류를
유지하고, `setpoint_mode` 필드는 `None`이며, `target`·`setpoint` 필드는 모두 NaN입니다.
