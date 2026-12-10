[← C++ API Reference](../07_cpp_api_reference.md) | [English](../../en/07_cpp_api_reference/types_description.md) | 한국어

# `types/description.hpp`

| 심볼 | 종류 | 설명 |
|---|---|---|
| [`HandSide`](#handside-열거형) | 열거형 | 왼손 / 오른손 |
| [`Finger`](#finger-열거형) | 열거형 | 손가락 종류 |
| [`TactileArea`](#tactilearea-열거형) | 열거형 | 촉각 영역 종류 |
| [`HandModel`](#handmodel-열거형) | 열거형 | 로봇 핸드 모델 |
| [`HandDescription`](#handdescription-구조체) | 구조체 | 모델의 배열 길이·순서·이름 |
| [`HandInfo`](#handinfo-구조체) | 구조체 | 로봇 핸드가 알려 준 정보 |
| [`parse_hand_model()`](#parse_hand_model-함수) | 함수 | 문자열 → `HandModel` |
| [`get_description()`](#get_description-함수) | 함수 | `HandModel` → `HandDescription` |

이 문서의 열거형 값은 바뀌지 않으며, 추가되는 값은 다음 번호를 사용합니다.

---

## `HandSide` 열거형

```cpp
enum class HandSide {
  Left  = 0,
  Right = 1,
};
```

---

## `Finger` 열거형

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

손가락의 종류입니다. `to_string()` 함수는 `"Thumb"`처럼 열거형 값의 이름을 반환합니다.

---

## `TactileArea` 열거형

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

촉각 센서 영역의 종류입니다. `Thumb` ~ `Baby` 값은 같은 이름의 [`Finger`](#finger-열거형) 값과 번호가 같습니다.
영역의 값은 [`TactileState`](types_state.md#tactilestate-클래스)에서 `TactileArea` 값으로 영역을 지정해 읽습니다. `to_string()` 함수는
`"Palm"`처럼 열거형 값의 이름을 반환합니다.

---

## `HandModel` 열거형

```cpp
enum class HandModel {
  Gen2  = 0,
  Gen2B = 1,
};

constexpr const char* to_string(HandModel model) noexcept;
```

모델에 따라 kinematics와 joint impedance의 최대 강성이 달라집니다. 어느 모델인지는 로봇 핸드
납품과 함께 알려드립니다. `to_string()` 함수는 `"gen2"` 또는 `"gen2b"`를 반환합니다.

---

## `HandDescription` 구조체

로봇 핸드 모델의 배열 길이·순서·이름입니다. [`Hand::get_description()`](hand.md#handget_description) 함수로 얻고,
로봇 핸드 없이 모델만으로 얻을 때는 [`get_description()`](#get_description-함수) 함수를 사용합니다.

| 필드 | 타입 | 설명 | 값 |
|---|---|---|---|
| `model` | `HandModel` | 배치의 모델 | `Gen2` 또는 `Gen2B` |
| `actuator_count` | `std::size_t` | 액추에이터 개수 | `16` |
| `joint_count` | `std::size_t` | 수동 관절(passive joint)을 포함한 관절 개수 | `21` |
| `active_joint_count` | `std::size_t` | 능동 관절(active joint) 개수 | `16` |
| `finger_count` | `std::size_t` | 손가락 개수 | `5` |
| `taxel_count` | `std::size_t` | 모든 촉각 영역의 taxel 개수 | `143` |
| `actuator_names` | `std::vector<std::string>` | 액추에이터 인덱스 순서의 액추에이터 이름 | `thumb_actuator0` ~ `baby_actuator3` |
| `joint_names` | `std::vector<std::string>` | 관절 인덱스 순서의 관절 이름 | `thumb_joint0` ~ `baby_joint4` |
| `receive_names` | `std::vector<std::string>` | 수신 데이터 종류 이름. [`CommsHealth`](types_diagnostics.md#commshealth-구조체)의 수신 필드 순서 | `position`·`velocity`·`current`·`status`·`thumb`·`index`·`middle`·`ring`·`baby`·`palm1_upper`·`palm1_lower`·`palm2` |
| `transmit_names` | `std::vector<std::string>` | 송신 데이터 종류 이름. [`CommsHealth`](types_diagnostics.md#commshealth-구조체)의 송신 필드 순서 | `command` |
| `fingers` | `std::vector<Finger>` | 모델이 가진 손가락, 순서대로 | `Thumb`·`Index`·`Middle`·`Ring`·`Baby` |
| `actuator_finger` | `std::vector<Finger>` | 액추에이터마다 속한 손가락 | [액추에이터 인덱스](#액추에이터-인덱스) 표 |
| `joint_finger` | `std::vector<Finger>` | 관절마다 속한 손가락 | [관절 인덱스](#관절-인덱스) 표 |
| `active_joints` | `std::vector<std::size_t>` | 능동 관절마다 관절 인덱스. 관절 명령의 순서 | [관절 인덱스](#관절-인덱스) 표 |
| `passive_joints` | `std::vector<std::size_t>` | 수동 관절의 관절 인덱스 | `4`·`8`·`12`·`16`·`20` |
| `tactile_areas` | `std::vector<TactileArea>` | 모델이 가진 촉각 영역. [`TactileState`](types_state.md#tactilestate-클래스)의 값 순서 | `Thumb`·`Index`·`Middle`·`Ring`·`Baby`·`Palm` |
| `tactile_area_sizes` | `std::vector<std::size_t>` | `tactile_areas` 필드와 같은 순서의 영역별 taxel 개수 | `17`·`17`·`17`·`17`·`17`·`58` |

---

## `HandInfo` 구조체

[`get_hand_info()`](hand.md#handget_hand_info) 함수가 반환하는, 로봇 핸드가 스스로 알려 준 정보입니다.
[`connect()`](hand.md#handconnect)할 때 읽고 [`disconnect()`](hand.md#handdisconnect) 뒤에도 유지됩니다. 로봇 핸드가
알려 주지 않은 필드는 빈 문자열이나 `std::nullopt`입니다.

| 필드 | 타입 | 설명 |
|---|---|---|
| `serial_number` | `std::string` | 로봇 핸드의 serial number |
| `firmware_version` | `std::string` | 마스터 보드의 펌웨어 코드 버전 |
| `hand_model` | `std::optional<HandModel>` | 로봇 핸드가 알려 준 모델. [`HandConfig`](types_config.md#handconfig-구조체)의 `hand_model` 필드와 다르면 [`connect()`](hand.md#handconnect)가 거부 |

---

## `parse_hand_model()` 함수

```cpp
constexpr std::optional<HandModel> parse_hand_model(std::string_view text) noexcept;
```

`"gen2"`·`"gen2b"`를 대소문자 구분 없이 읽고, 그 밖의 문자열이면 `std::nullopt`를 반환합니다.

---

## `get_description()` 함수

```cpp
const HandDescription& get_description(HandModel model);
```

인자로 받은 모델의 [`HandDescription`](#handdescription-구조체) 구조체를 반환합니다. [`Hand`](hand.md#hand-클래스) 객체 없이
호출할 수 있습니다.

**Parameters**     ｜ `model`: `Gen2` 또는 `Gen2B`<br>
**Returns**        ｜ `HandDescription` 참조. 같은 모델이면 프로그램이 끝날 때까지 같은 객체<br>
**Throws**         ｜ E103: `model` 인자가 `HandModel` 열거형의 값이 아닐 때<br>
**Notes**          ｜ [`Hand::get_description()`](hand.md#handget_description) 함수도 같은 객체를 반환합니다

---

## 배열 규칙

배열의 길이는 [`HandDescription`](#handdescription-구조체)의 개수 필드를 따릅니다.

| 데이터 | 길이 | 값 | 단위 |
|---|---|---:|---|
| 액추에이터 position | `actuator_count` | 16 | 엔코더 카운트 |
| 액추에이터 velocity | `actuator_count` | 16 | rpm |
| 액추에이터 current | `actuator_count` | 16 | mA |
| 액추에이터 effort 명령 · limit | `actuator_count` | 16 | 정격 전류의 0.1% |
| 능동 관절 명령 | `active_joint_count` | 16 | rad |
| 관절 position | `joint_count` | 21 | rad |
| 관절 velocity | `joint_count` | 21 | rad/s |
| 관절 effort | `joint_count` | 21 | N·m |

인덱스 공간은 세 가지입니다.

- **액추에이터 인덱스**: 길이 `actuator_count`. 액추에이터의 position·velocity·current, effort 명령·limit
- **능동 관절(active joint) 인덱스**: 길이 `active_joint_count`. 관절 명령, joint impedance 강성.
  액추에이터 인덱스와 손가락별 묶음이 같지만, 같은 인덱스의 관절과 액추에이터가 같은 회전축을 뜻하지는 않습니다
- **관절 인덱스**: 길이 `joint_count`. [`JointState`](types_state.md#jointstate-구조체) 구조체의 position·velocity·effort.
  수동 관절(passive joint)을 포함합니다

다음 표는 인덱스별 배치입니다.

### 액추에이터 인덱스

| 인덱스 | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 | 12 | 13 | 14 | 15 |
|:---|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| 손가락 | T | T | T | T | I | I | I | M | M | M | R | R | R | B | B | B |

### 능동 관절 인덱스

| 인덱스 | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 | 12 | 13 | 14 | 15 |
|:---|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| 손가락 | T | T | T | T | I | I | I | M | M | M | R | R | R | B | B | B |

### 관절 인덱스

| 인덱스 | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 | 12 | 13 | 14 | 15 | 16 | 17 | 18 | 19 | 20 |
|:---|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| 손가락 | T | T | T | T | T | I | I | I | I | M | M | M | M | R | R | R | R | B | B | B | B |
| 능동 관절 인덱스 | 0 | 1 | 2 | 3 | 없음 | 4 | 5 | 6 | 없음 | 7 | 8 | 9 | 없음 | 10 | 11 | 12 | 없음 | 13 | 14 | 15 | 없음 |

T=엄지 · I=검지 · M=중지 · R=약지 · B=소지. 수동 관절은 각 손가락 그룹의 마지막
슬롯이고, 명령 대상이 아니며 값은 `JointState` 구조체로만 읽을 수 있습니다.
