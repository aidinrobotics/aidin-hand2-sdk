[← AIDIN Hand Gen2 SDK](../../README.ko.md) | [English](../en/01_specification.md) | 한국어

# 사양

AIDIN Hand Gen2의 하드웨어 사양입니다.

## 목차

&nbsp;&nbsp;[**1. 주요 사양**](#1-주요-사양)<br>
&nbsp;&nbsp;[**2. Joint와 actuator**](#2-joint와-actuator)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[2.1 전체 joint](#21-전체-joint)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[2.2 Active joint](#22-active-joint)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[2.3 Actuator](#23-actuator)<br>
&nbsp;&nbsp;[**3. Tactile 센서**](#3-tactile-센서)

## 1. 주요 사양

다음 그림은 정면과 측면에서 본 외형 치수이며, 단위는 mm입니다. thumb을 펼친 그림의 자세에서 전체 폭은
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

### 2.1 전체 joint

passive `joint4`를 포함한 joint는 21개입니다. 다음 그림은 모든 joint가 0 rad인 양손에서 joint의 인덱스와 + 회전
방향입니다. 회전 방향은 index finger에만 그렸고, middle·ring·baby finger는 index finger와 같습니다.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/specification/joint_index_dark.svg">
  <img src="../assets/specification/joint_index.svg" alt="AIDIN Hand Gen2 joint 인덱스와 회전 방향">
</picture>

| 인덱스 | Joint |
|---|---|
| 0 | `thumb_joint0` |
| 1 | `thumb_joint1` |
| 2 | `thumb_joint2` |
| 3 | `thumb_joint3` |
| 4 | `thumb_joint4` |
| 5 | `index_joint1` |
| 6 | `index_joint2` |
| 7 | `index_joint3` |
| 8 | `index_joint4` |
| 9 | `middle_joint1` |
| 10 | `middle_joint2` |
| 11 | `middle_joint3` |
| 12 | `middle_joint4` |
| 13 | `ring_joint1` |
| 14 | `ring_joint2` |
| 15 | `ring_joint3` |
| 16 | `ring_joint4` |
| 17 | `baby_joint1` |
| 18 | `baby_joint2` |
| 19 | `baby_joint3` |
| 20 | `baby_joint4` |

### 2.2 Active joint

passive `joint4`를 뺀 active joint는 16개입니다. 다음 그림은 같은 자세에서 active joint의 인덱스입니다.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/specification/active_joint_index_dark.svg">
  <img src="../assets/specification/active_joint_index.svg" alt="AIDIN Hand Gen2 active joint 인덱스와 회전 방향">
</picture>

| 인덱스 | Active joint |
|---|---|
| 0 | `thumb_joint0` |
| 1 | `thumb_joint1` |
| 2 | `thumb_joint2` |
| 3 | `thumb_joint3` |
| 4 | `index_joint1` |
| 5 | `index_joint2` |
| 6 | `index_joint3` |
| 7 | `middle_joint1` |
| 8 | `middle_joint2` |
| 9 | `middle_joint3` |
| 10 | `ring_joint1` |
| 11 | `ring_joint2` |
| 12 | `ring_joint3` |
| 13 | `baby_joint1` |
| 14 | `baby_joint2` |
| 15 | `baby_joint3` |

### 2.3 Actuator

actuator는 16개이고, finger 순서는 active joint와 같습니다.

| 인덱스 | Actuator |
|---|---|
| 0 | `thumb_actuator0` |
| 1 | `thumb_actuator1` |
| 2 | `thumb_actuator2` |
| 3 | `thumb_actuator3` |
| 4 | `index_actuator1` |
| 5 | `index_actuator2` |
| 6 | `index_actuator3` |
| 7 | `middle_actuator1` |
| 8 | `middle_actuator2` |
| 9 | `middle_actuator3` |
| 10 | `ring_actuator1` |
| 11 | `ring_actuator2` |
| 12 | `ring_actuator3` |
| 13 | `baby_actuator1` |
| 14 | `baby_actuator2` |
| 15 | `baby_actuator3` |

actuator는 링키지 메커니즘으로 finger를 움직이므로 joint와 일대일로 대응하지 않습니다.

## 3. Tactile 센서

그림의 번호 하나가 taxel 하나입니다. 다음 그림은 양손을 손바닥 쪽에서 본 모습입니다. thumb은 센서가 보이도록 손에서 떼어 옆에 세웠습니다.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/specification/tactile_area_dark.svg">
  <img src="../assets/specification/tactile_area.svg" alt="AIDIN Hand Gen2 tactile 영역별 taxel 번호">
</picture>

그림 번호는 영역마다 0부터 셉니다. palm은 taxel 58개가 한 영역이며, 그림의 괄호선이 palm 번호 0~57의 범위입니다.

| 영역 | 번호 |
|---|---|
| thumb | 0~16 |
| index | 0~16 |
| middle | 0~16 |
| ring | 0~16 |
| baby | 0~16 |
| palm | 0~57 |
