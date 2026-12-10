[← C++ API Reference](../07_cpp_api_reference.md) | [English](../../en/07_cpp_api_reference/types_description.md) | 한국어

# `types/description.hpp`

| 심볼 | 종류 | 설명 |
|---|---|---|
| [`HandSide`](#enum-handside) | enum | 왼손 / 오른손 |
| [`Finger`](#enum-finger) | enum | finger 종류 |
| [`TactileArea`](#enum-tactilearea) | enum | tactile 영역 종류 |
| [`HandModel`](#enum-handmodel) | enum | 로봇 핸드 모델 |
| [`to_string()`](#to_string) | function | `HandModel` → 문자열 |
| [`parse_hand_model()`](#parse_hand_model) | function | 문자열 → `HandModel` |
| [`HandDescription`](#handdescription) | struct | 모델의 배열 길이·순서·이름 |
| [`get_description()`](#get_description) | function | `HandModel` → `HandDescription` |
| [`HandInfo`](#handinfo) | struct | 로봇 핸드가 알려 준 정보 |

---

## enum `HandSide`

```cpp
enum class HandSide {
  Left  = 0,
  Right = 1,
};
```

---

## enum `Finger`

```cpp
enum class Finger {
  Thumb  = 0,
  Index  = 1,
  Middle = 2,
  Ring   = 3,
  Baby   = 4,
};

constexpr const char* to_string(Finger finger) noexcept;
```

finger의 종류입니다. `to_string()` 함수는 `"Thumb"`처럼 enum 이름을 반환합니다.

---

## enum `TactileArea`

```cpp
enum class TactileArea {
  Thumb  = 0,
  Index  = 1,
  Middle = 2,
  Ring   = 3,
  Baby   = 4,
  Palm   = 5,
};

constexpr const char* to_string(TactileArea area) noexcept;
```

tactile 센서 영역의 종류입니다. `Thumb`~`Baby` 값은 같은 이름의 [`Finger`](#enum-finger) 값과 번호가 같습니다.
영역의 값은 [`TactileState`](types_state.md#tactilestate)에서 이 값으로 골라 읽습니다. `to_string()` 함수는
`"Palm"`처럼 enum 이름을 반환합니다.

---

## enum `HandModel`

```cpp
enum class HandModel {
  Gen2  = 0,
  Gen2B = 1,
};
```

모델에 따라 kinematics와 joint impedance의 hard stiffness가 달라집니다. 어느 모델인지는 로봇 핸드
전달과 함께 알려드립니다. 이 파일의 enum 번호는 바뀌지 않습니다.

### `to_string()`

```cpp
constexpr const char* to_string(HandModel model) noexcept;
```

`"gen2"` 또는 `"gen2b"`를 반환합니다.

### `parse_hand_model()`

```cpp
constexpr std::optional<HandModel> parse_hand_model(std::string_view text) noexcept;
```

`"gen2"`·`"gen2b"`를 대소문자 구분 없이 읽고, 그 밖의 문자열이면 `std::nullopt`를 반환합니다.

---

## `HandDescription`

로봇 핸드 모델의 배열 길이·순서·이름입니다. [`Hand::get_description()`](hand.md#handget_description)으로 얻고,
로봇 핸드 없이 모델만으로 얻을 때는 [`get_description()`](#get_description)을 사용합니다.

| 필드 | 타입 | 설명 | Gen2·Gen2B |
|---|---|---|---|
| `model` | `HandModel` | 배치의 모델 | `Gen2` 또는 `Gen2B` |
| `actuator_count` | `std::size_t` | actuator 개수 | `16` |
| `joint_count` | `std::size_t` | passive joint를 포함한 joint 개수 | `21` |
| `active_joint_count` | `std::size_t` | active joint 개수 | `16` |
| `finger_count` | `std::size_t` | finger 개수 | `5` |
| `taxel_count` | `std::size_t` | 모든 tactile 영역의 taxel 개수 | `143` |
| `actuator_names` | `std::vector<std::string>` | actuator 인덱스 순서의 actuator 이름 | `thumb_actuator0`~`baby_actuator3` |
| `joint_names` | `std::vector<std::string>` | joint 인덱스 순서의 joint 이름 | `thumb_joint0`~`baby_joint4` |
| `frame_names` | `std::vector<std::string>` | CAN 프레임 이름. [`Diagnostics`](types_diagnostics.md#diagnostics)의 `link_health` 필드 순서 | `position`·`velocity`·`current`·`status_word`·`thumb`·`index`·`middle`·`ring`·`baby`·`palm1_upper`·`palm1_lower`·`palm2` |
| `fingers` | `std::vector<Finger>` | 모델이 가진 finger, 순서대로 | `Thumb`·`Index`·`Middle`·`Ring`·`Baby` |
| `actuator_finger` | `std::vector<Finger>` | actuator마다 속한 finger | [actuator 인덱스](#actuator-인덱스) 표 |
| `joint_finger` | `std::vector<Finger>` | joint마다 속한 finger | [joint 인덱스](#joint-인덱스) 표 |
| `active_joints` | `std::vector<std::size_t>` | active joint마다 joint 인덱스. joint 명령의 순서 | [joint 인덱스](#joint-인덱스) 표 |
| `passive_joints` | `std::vector<std::size_t>` | passive joint의 joint 인덱스 | `4`·`8`·`12`·`16`·`20` |
| `tactile_areas` | `std::vector<TactileArea>` | 모델이 가진 tactile 영역. [`TactileState`](types_state.md#tactilestate)의 값 순서 | `Thumb`·`Index`·`Middle`·`Ring`·`Baby`·`Palm` |
| `tactile_area_sizes` | `std::vector<std::size_t>` | `tactile_areas` 필드와 같은 순서의 영역별 taxel 개수 | `17`·`17`·`17`·`17`·`17`·`58` |
| `count_per_revolution` | `double` | 모터 1회전당 encoder count | `1024` |
| `rated_current_mA` | `double` | 정격 전류 [mA]. effort가 `1000`일 때의 전류 | `400` |
| `joint_lower_rad` | `std::vector<double>` | joint마다 동작 범위의 하한 [rad] | [12.1 Joint별 동작 범위](../12_workspace_limits.md#1-joint별-동작-범위)의 하한 |
| `joint_upper_rad` | `std::vector<double>` | joint마다 동작 범위의 상한 [rad] | [12.1 Joint별 동작 범위](../12_workspace_limits.md#1-joint별-동작-범위)의 상한 |
| `control_period_ms` | `double` | 제어·통신 루프 주기 [ms] | `2.0` |

---

## `get_description()`

```cpp
const HandDescription& get_description(HandModel model);
```

인자로 받은 모델의 [`HandDescription`](#handdescription)을 반환합니다. [`Hand`](hand.md#hand)를 만들기 전이나
로봇 핸드 없이 배열 길이를 정할 때 사용합니다.

**Parameters**     ｜ `model`: `Gen2` 또는 `Gen2B`<br>
**Returns**        ｜ `HandDescription` 참조. 같은 모델이면 프로그램이 끝날 때까지 같은 객체<br>
**Throws**         ｜ E103: `model` 인자가 `HandModel` enum의 값이 아닐 때<br>
**Notes**          ｜ [`Hand::get_description()`](hand.md#handget_description)도 같은 객체를 반환합니다

---

## `HandInfo`

[`get_hand_info()`](hand.md#handget_hand_info)가 반환하는, 로봇 핸드가 스스로 알려 준 정보입니다.
[`connect()`](hand.md#handconnect)할 때 읽고 [`disconnect()`](hand.md#handdisconnect) 뒤에도 유지됩니다. 로봇 핸드가
알려 주지 않은 필드는 빈 문자열이나 `std::nullopt`입니다.

| 필드 | 타입 | 설명 |
|---|---|---|
| `serial_number` | `std::string` | 로봇 핸드의 serial number |
| `firmware_version` | `std::string` | 마스터 보드의 펌웨어 코드 버전 |
| `hand_model` | `std::optional<HandModel>` | 로봇 핸드가 알려 준 모델. [`HandConfig`](types_config.md#handconfig)의 `hand_model` 필드와 다르면 [`connect()`](hand.md#handconnect)가 거부 |

---

## 배열 규칙

배열의 길이는 [`HandDescription`](#handdescription)의 개수 필드를 따릅니다.

| 데이터 | 길이 | Gen2·Gen2B | 단위 |
|---|---|---:|---|
| Actuator position | `actuator_count` | 16 | encoder count |
| Actuator velocity | `actuator_count` | 16 | rpm |
| Actuator current | `actuator_count` | 16 | mA |
| Actuator effort 명령 · limit | `actuator_count` | 16 | 정격 전류의 0.1% |
| Active joint 명령 | `active_joint_count` | 16 | rad |
| Joint position | `joint_count` | 21 | rad |
| Joint velocity | `joint_count` | 21 | rad/s |
| Joint effort | `joint_count` | 21 | N·m |

인덱스 공간은 세 가지입니다.

- **actuator 인덱스**: 길이 `actuator_count`. actuator의 position·velocity·current, effort 명령·limit
- **active joint 인덱스**: 길이 `active_joint_count`. joint 명령, joint impedance stiffness. Gen2·Gen2B에서는
  actuator 인덱스와 finger별 묶음이 같지만, 같은 인덱스의 joint와 actuator가 같은 회전축을 뜻하지는 않습니다
- **joint 인덱스**: 길이 `joint_count`. [`JointState`](types_state.md#jointstate)의 position·velocity·effort.
  passive를 포함합니다

다음 표는 Gen2·Gen2B의 배치입니다.

### actuator 인덱스

| 인덱스 | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 | 12 | 13 | 14 | 15 |
|:---|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| Finger | T | T | T | T | I | I | I | M | M | M | R | R | R | B | B | B |

### active joint 인덱스

| 인덱스 | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 | 12 | 13 | 14 | 15 |
|:---|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| Finger | T | T | T | T | I | I | I | M | M | M | R | R | R | B | B | B |

### joint 인덱스

| 인덱스 | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 | 12 | 13 | 14 | 15 | 16 | 17 | 18 | 19 | 20 |
|:---|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| Finger | T | T | T | T | T | I | I | I | I | M | M | M | M | R | R | R | R | B | B | B | B |
| Active joint 인덱스 | 0 | 1 | 2 | 3 | 없음 | 4 | 5 | 6 | 없음 | 7 | 8 | 9 | 없음 | 10 | 11 | 12 | 없음 | 13 | 14 | 15 | 없음 |

T=Thumb · I=Index · M=Middle · R=Ring · B=Baby. passive joint는 각 finger 그룹의 마지막
슬롯이고, 명령 대상이 아니며 관측값(`JointState`)으로만 전달됩니다.
