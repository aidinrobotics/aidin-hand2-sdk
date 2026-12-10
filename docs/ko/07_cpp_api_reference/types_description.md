[← C++ API Reference](../07_cpp_api_reference.md) | [English](../../en/07_cpp_api_reference/types_description.md) | 한국어

# `types/description.hpp`

| 심볼 | 종류 | 설명 |
|---|---|---|
| [`HandSide`](#handside-열거형) | 열거형 | 로봇 핸드 좌우 구분 (왼손/오른손) |
| [`Finger`](#finger-열거형) | 열거형 | 손가락 종류 |
| [`TactileArea`](#tactilearea-열거형) | 열거형 | 촉각 영역 종류 |
| [`HandModel`](#handmodel-열거형) | 열거형 | 로봇 핸드 모델 |
| [`HandDescription`](#handdescription-구조체) | 구조체 | 모델의 배열 길이·순서·이름 |
| [`HandInfo`](#handinfo-구조체) | 구조체 | 로봇 핸드가 스스로 보고한 정보 |
| [`parse_hand_model()`](#parse_hand_model-함수) | 함수 | 문자열 → `HandModel` 값 |
| [`get_description()`](#get_description-함수) | 함수 | `HandModel` 값 → `HandDescription` 구조체 |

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

촉각 센서 영역의 종류입니다. `Thumb` ~ `Baby` 값은 같은 이름의 [`Finger`](#finger-열거형) 열거형 값과 번호가 같습니다.
촉각 영역의 값은 [`TactileState`](types_state.md#tactilestate-클래스) 객체에서 `TactileArea` 값으로 영역을 지정해 읽습니다. `to_string()` 함수는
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

`HandModel` 값에 따라 kinematics와 joint impedance의 최대 강성이 달라집니다. 로봇 핸드의 모델은 납품할 때 함께
안내합니다. `to_string()` 함수는 `"gen2"` 또는 `"gen2b"`를 반환합니다.

---

## `HandDescription` 구조체

로봇 핸드 모델의 배열 길이·순서·이름입니다. [`Hand::get_description()`](hand.md#handget_description) 함수로 읽습니다.
`Hand` 객체 없이 읽을 때는 [`get_description()`](#get_description-함수) 함수에 `HandModel` 열거형 값을 전달합니다.

| 필드 | 타입 | 설명 | 값 |
|---|---|---|---|
| `model` | [`HandModel`](#handmodel-열거형) | 로봇 핸드 모델 | `Gen2` 또는 `Gen2B` |
| `actuator_count` | `std::size_t` | 액추에이터 개수 | `16` |
| `joint_count` | `std::size_t` | 수동 관절(passive joint)을 포함한 관절 개수 | `21` |
| `active_joint_count` | `std::size_t` | 능동 관절(active joint) 개수 | `16` |
| `finger_count` | `std::size_t` | 손가락 개수 | `5` |
| `taxel_count` | `std::size_t` | 모든 촉각 영역의 taxel 개수 | `143` |
| `actuator_names` | `std::vector<std::string>` | 액추에이터 인덱스 순서의 액추에이터 이름 | `thumb_actuator0` ~ `baby_actuator3` |
| `joint_names` | `std::vector<std::string>` | 관절 인덱스 순서의 관절 이름 | `thumb_joint0` ~ `baby_joint4` |
| `receive_names` | `std::vector<std::string>` | 수신 데이터 종류 이름<br>[`CommsHealth`](types_diagnostics.md#commshealth-구조체) 구조체의 수신 필드 순서 | `position`·`velocity`·`current`·`status`·`thumb`·`index`·`middle`·`ring`·`baby`·`palm1_upper`·`palm1_lower`·`palm2` |
| `transmit_names` | `std::vector<std::string>` | 송신 데이터 종류 이름<br>[`CommsHealth`](types_diagnostics.md#commshealth-구조체) 구조체의 송신 필드 순서 | `command` |
| `fingers` | [`std::vector<Finger>`](#finger-열거형) | 로봇 핸드가 가진 `Finger` 열거형 값과 순서 | `Thumb`·`Index`·`Middle`·`Ring`·`Baby` |
| `actuator_finger` | [`std::vector<Finger>`](#finger-열거형) | `actuator_finger[i]`: 액추에이터 인덱스 `i`가 속한 `Finger` 열거형 값<br>길이: `actuator_count` | 원소 0\~3: `Thumb`<br>원소 4\~6: `Index`<br>원소 7\~9: `Middle`<br>원소 10\~12: `Ring`<br>원소 13\~15: `Baby` |
| `joint_finger` | [`std::vector<Finger>`](#finger-열거형) | `joint_finger[i]`: 관절 인덱스 `i`가 속한 `Finger` 열거형 값<br>길이: `joint_count` | 원소 0\~4: `Thumb`<br>원소 5\~8: `Index`<br>원소 9\~12: `Middle`<br>원소 13\~16: `Ring`<br>원소 17\~20: `Baby` |
| `active_joints` | `std::vector<std::size_t>` | `active_joints[i]`: 관절 명령의 `i`번째 원소에 대응하는 관절 인덱스<br>길이: `active_joint_count` | `0`·`1`·`2`·`3`·`5`·`6`·`7`·`9`·`10`·`11`·`13`·`14`·`15`·`17`·`18`·`19` |
| `passive_joints` | `std::vector<std::size_t>` | `passive_joints[i]`: `fingers[i]`에 해당하는 수동 관절의 관절 인덱스<br>길이: `finger_count` | `Thumb`: 인덱스 4<br>`Index`: 인덱스 8<br>`Middle`: 인덱스 12<br>`Ring`: 인덱스 16<br>`Baby`: 인덱스 20 |
| `tactile_areas` | [`std::vector<TactileArea>`](#tactilearea-열거형) | 로봇 핸드가 가진 `TactileArea` 열거형 값과 순서<br>[`TactileState`](types_state.md#tactilestate-클래스) 클래스의 값 순서 | `Thumb`·`Index`·`Middle`·`Ring`·`Baby`·`Palm` |
| `tactile_area_sizes` | `std::vector<std::size_t>` | `tactile_areas` 필드와 같은 순서의 영역별 taxel 개수 | `17`·`17`·`17`·`17`·`17`·`58` |

배열 필드는 인덱스로 읽습니다. 다음은 관절마다 이름, `Finger` 값, 각도를 출력하는 예입니다.

```cpp
const ah2::HandDescription& description = hand.get_description();

ah2::HandState state(description);
hand.get_state(state);

for (std::size_t joint = 0; joint < description.joint_count; ++joint) {
  std::printf("%s (%s): %.3f rad\n", description.joint_names[joint].c_str(),
              ah2::to_string(description.joint_finger[joint]),
              state.joints.position_rad[joint]);
}
```

---

## `HandInfo` 구조체

[`get_hand_info()`](hand.md#handget_hand_info) 함수가 반환하는, 로봇 핸드가 스스로 보고한 정보입니다.
[`connect()`](hand.md#handconnect) 함수가 로봇 핸드에서 읽고, 값은 [`disconnect()`](hand.md#handdisconnect) 함수를 호출한
뒤에도 유지됩니다. 로봇 핸드가 보고하지 않은 필드는 빈 문자열이나 `std::nullopt`입니다.

| 필드 | 타입 | 설명 |
|---|---|---|
| `serial_number` | `std::string` | 로봇 핸드의 serial number |
| `firmware_version` | `std::string` | 마스터 보드의 펌웨어 코드 버전 |
| `hand_model` | [`std::optional<HandModel>`](#handmodel-열거형) | 로봇 핸드가 보고한 모델<br>[`HandConfig`](types_config.md#handconfig-구조체) 구조체의 `hand_model` 필드와 다른 경우: `connect()` 함수의 E111 예외 |

---

## `parse_hand_model()` 함수

```cpp
constexpr std::optional<HandModel> parse_hand_model(std::string_view text) noexcept;
```

`text` 인자가 `"gen2"`이면 `Gen2` 값을, `"gen2b"`이면 `Gen2B` 값을 반환하고(대소문자 구분 없음), 그 밖의 문자열이면
`std::nullopt`를 반환합니다.

---

## `get_description()` 함수

```cpp
const HandDescription& get_description(HandModel model);
```

`model` 인자로 전달한 모델의 [`HandDescription`](#handdescription-구조체) 구조체를 반환합니다.
[`Hand`](hand.md#hand-클래스) 객체 없이 호출할 수 있습니다.

**Parameters**     ｜ `model`: `Gen2` 또는 `Gen2B`<br>
**Returns**        ｜ `HandDescription` 객체의 참조. 같은 모델이면 프로그램이 끝날 때까지 같은 객체<br>
**Throws**         ｜ E103(`model`이 `HandModel`에 정의되지 않은 값인 경우)<br>
**Notes**          ｜ [`Hand::get_description()`](hand.md#handget_description) 함수도 같은 객체를 반환합니다

---

## 배열 규칙

배열의 길이는 [`HandDescription`](#handdescription-구조체) 구조체의 개수 필드 값과 같습니다.

| 데이터 | 길이 | 값 | 단위 |
|---|---|---:|---|
| 액추에이터 위치 | `actuator_count` | 16 | 엔코더 카운트 |
| 액추에이터 속도 | `actuator_count` | 16 | rpm |
| 액추에이터 전류 | `actuator_count` | 16 | mA |
| 액추에이터 effort 명령·max effort | `actuator_count` | 16 | 정격 전류의 0.1% |
| 능동 관절(active joint) 명령 | `active_joint_count` | 16 | rad |
| 관절 각도 | `joint_count` | 21 | rad |
| 관절 속도 | `joint_count` | 21 | rad/s |
| 관절 추정 토크 | `joint_count` | 21 | N·m |

인덱스 공간은 다음 3가지입니다.

- **액추에이터 인덱스**: 길이 `actuator_count`. 액추에이터의 위치·속도·전류, effort 명령, max effort
- **능동 관절 인덱스**: 길이 `active_joint_count`. 관절 명령, joint impedance controller의 강성.
  액추에이터 인덱스와 손가락별 묶음이 같지만, 같은 인덱스의 관절과 액추에이터는 서로 대응하지 않습니다
- **관절 인덱스**: 길이 `joint_count`. [`JointState`](types_state.md#jointstate-구조체) 구조체의 각도·속도·추정 토크.
  수동 관절(passive joint)을 포함합니다

인덱스마다 대응하는 관절·액추에이터 이름은 [1.2.1 전체 관절](../01_specification.md#21-전체-관절),
[1.2.2 능동 관절](../01_specification.md#22-능동-관절), [1.2.3 액추에이터](../01_specification.md#23-액추에이터)의 표에 있습니다.
수동 관절은 손가락마다 마지막 관절 인덱스이고, 관절 명령에 포함되지 않으며 `JointState` 구조체에서 값을 읽을 수만 있습니다.
