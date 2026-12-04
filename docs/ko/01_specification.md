[← AIDIN Hand Gen2 SDK](../../README.ko.md) | [English](../en/01_specification.md) | 한국어

# 사양

AIDIN Hand Gen2의 하드웨어 사양입니다.

## 목차

&nbsp;&nbsp;[**1. 주요 사양**](#1-주요-사양)<br>
&nbsp;&nbsp;[**2. Joint와 actuator**](#2-joint와-actuator)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[2.1 Active joint](#21-active-joint)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[2.2 전체 joint](#22-전체-joint)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[2.3 Actuator](#23-actuator)<br>
&nbsp;&nbsp;[**3. Tactile 센서**](#3-tactile-센서)

## 1. 주요 사양

다음 그림은 정면과 측면에서 본 외형 치수이며, 단위는 mm입니다. 엄지를 펼친 그림의 자세에서 전체 폭은
243.5 mm입니다.

<img src="../assets/specification/dimensions.png" alt="AIDIN Hand Gen2 정면과 측면 외형 치수, 단위 mm" width="900">

| 항목 | 값 |
|---|---|
| Degrees of freedom (hand) | 21 DoF(active 16, passive 5) |
| Degrees of freedom (finger) | thumb 4 DoF, finger 3 DoF |
| Fingertip force | 23 N |
| Payload | 28 kg |
| Joint speed | 140°/s |
| Size | 220 × 95 × 75.5 mm |
| Weight | 1.25 kg |
| Tactile sensor | 143 EA(finger 85 EA, palm 58 EA) |
| Tactile sampling rate | 100 Hz |
| Communication | CAN FD |
| Control rate | 500 Hz |
| Mount | ISO 9409-1-50-4-M6 |
| Model | `HandModel::Gen2`, `HandModel::Gen2B` |

`HandModel::Gen2B`는 로봇 핸드를 전달할 때 따로 안내하며, 그 외에는 `HandModel::Gen2`를 씁니다.

## 2. Joint와 actuator

SDK API가 주고받는 배열의 길이와 순서는 모두
[`HandDescription`](07_cpp_api_reference/types_description.md#handdescription)이 정합니다. `HandDescription`은
`Hand`의 [`get_description()`](07_cpp_api_reference/hand.md#handget_description)으로 읽습니다. 길이는
`active_joint_count`·`joint_count`·`actuator_count` 필드에, 이름은 배열 순서대로 `joint_names`·`actuator_names`
필드에 있습니다. 아래 표는 `HandModel::Gen2`와 `HandModel::Gen2B`의 값이며, 두 모델은 배열의 길이와 순서가 같습니다.

### 2.1 Active joint

명령과 controller 설정의 joint 배열은 active joint 16개입니다. thumb 4개 뒤에 index, middle, ring, baby가 3개씩
이어집니다. 다음 그림은 모든 joint가 0 rad인 양손에서 active joint의 배열 인덱스와 + 회전 방향입니다. passive
joint는 명령 배열에 없으므로 번호가 없습니다. 회전 방향은 index finger에만 그렸고, middle·ring·baby finger는
index finger와 같습니다.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/specification/active_joint_index_dark.svg">
  <img src="../assets/specification/active_joint_index.svg" alt="AIDIN Hand Gen2 active joint 배열 인덱스와 회전 방향">
</picture>

다음 표의 인덱스는 배열 위치입니다.

| 배열 인덱스 | Active joint |
|---|---|
| 0~3 | `thumb_joint0`~`thumb_joint3` |
| 4~6 | `index_joint1`~`index_joint3` |
| 7~9 | `middle_joint1`~`middle_joint3` |
| 10~12 | `ring_joint1`~`ring_joint3` |
| 13~15 | `baby_joint1`~`baby_joint3` |

### 2.2 전체 joint

passive `joint4`를 포함한 joint 배열은 길이가 21입니다. [`HandState`](07_cpp_api_reference/types_state.md#handstate)의
`joints` 필드가 이 순서를 따릅니다. 다음 그림은 같은 자세에서 joint 배열의 인덱스이고, 점선 칩이 passive joint입니다.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/specification/joint_index_dark.svg">
  <img src="../assets/specification/joint_index.svg" alt="AIDIN Hand Gen2 joint 배열 인덱스와 회전 방향">
</picture>

다음 표는 joint 배열 인덱스와 active joint 인덱스의 대응입니다.

| 배열 인덱스 | Joint | Active joint 인덱스 |
|---|---|---|
| 0~3 | `thumb_joint0`~`thumb_joint3` | 0~3 |
| 4 | `thumb_joint4` | passive |
| 5~7 | `index_joint1`~`index_joint3` | 4~6 |
| 8 | `index_joint4` | passive |
| 9~11 | `middle_joint1`~`middle_joint3` | 7~9 |
| 12 | `middle_joint4` | passive |
| 13~15 | `ring_joint1`~`ring_joint3` | 10~12 |
| 16 | `ring_joint4` | passive |
| 17~19 | `baby_joint1`~`baby_joint3` | 13~15 |
| 20 | `baby_joint4` | passive |

### 2.3 Actuator

actuator 배열의 길이는 16이고, finger 순서는 active joint와 같습니다.

| 배열 인덱스 | Actuator |
|---|---|
| 0~3 | `thumb_actuator0`~`thumb_actuator3` |
| 4~6 | `index_actuator1`~`index_actuator3` |
| 7~9 | `middle_actuator1`~`middle_actuator3` |
| 10~12 | `ring_actuator1`~`ring_actuator3` |
| 13~15 | `baby_actuator1`~`baby_actuator3` |

같은 인덱스의 joint와 actuator가 물리적으로 일대일 대응하는 것은 아닙니다. SDK가 kinematics로 두 공간 사이의
값을 변환합니다([6.6 Kinematics](06_cpp_usage_guide.md#6-kinematics)).

## 3. Tactile 센서

그림의 번호 하나가 taxel(감지 점) 하나입니다. 다음 그림은 양손을 손바닥 쪽에서 본 모습입니다. thumb은 패드가 보이도록 손에서 떼어 옆에 세웠습니다.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/specification/tactile_dark.svg">
  <img src="../assets/specification/tactile.svg" alt="AIDIN Hand Gen2 tactile sensor 번호">
</picture>

[`HandState`](07_cpp_api_reference/types_state.md#handstate)의 `tactile` 필드는 영역별 taxel 값을 담고, 영역은
[`TactileArea`](07_cpp_api_reference/types_description.md#enum-tactilearea) 값으로 고릅니다. 그림 번호는 영역 안의
인덱스와 같습니다. palm은 taxel 58개가 한 영역이며, 번호는 그림의 palm1 upper·palm1 lower·palm2를 차례로 이어
0~57입니다.

영역 목록과 영역별 taxel 수는 [`HandDescription`](07_cpp_api_reference/types_description.md#handdescription)의
`tactile_areas`·`tactile_area_sizes` 필드에 있습니다. 다음 표는 `HandModel::Gen2`와 `HandModel::Gen2B`의 값입니다.

| 영역 | 그림 번호 | 읽는 코드 |
|---|---|---|
| thumb | 0~16 | `tactile[TactileArea::Thumb]` |
| index | 0~16 | `tactile[TactileArea::Index]` |
| middle | 0~16 | `tactile[TactileArea::Middle]` |
| ring | 0~16 | `tactile[TactileArea::Ring]` |
| baby | 0~16 | `tactile[TactileArea::Baby]` |
| palm | 0~57 | `tactile[TactileArea::Palm]` |

예를 들어 index finger의 7번 taxel은 `state.tactile[TactileArea::Index][7]`이고, palm의 45번 taxel은
`state.tactile[TactileArea::Palm][45]`입니다.

tactile 값을 읽고 bias를 다루는 방법은 [6.7.3 TactileState](06_cpp_usage_guide.md#73-tactilestate)에 있습니다.
