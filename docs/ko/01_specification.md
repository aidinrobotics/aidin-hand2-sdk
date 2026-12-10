[← AIDIN Hand Gen2 SDK](../../README.ko.md) | [English](../en/01_specification.md) | 한국어

# 사양

AIDIN Hand Gen2의 하드웨어 사양입니다.

## 목차

&nbsp;&nbsp;[**1. 주요 사양**](#1-주요-사양)<br>
&nbsp;&nbsp;[**2. 관절과 액추에이터**](#2-관절과-액추에이터)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[2.1 전체 관절](#21-전체-관절)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[2.2 능동 관절](#22-능동-관절)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[2.3 액추에이터](#23-액추에이터)<br>
&nbsp;&nbsp;[**3. 촉각 센서**](#3-촉각-센서)

## 1. 주요 사양

다음 그림은 정면과 측면에서 본 외형 치수이며, 단위는 mm입니다. 엄지를 펼친 그림의 자세에서 전체 폭은
243.5 mm입니다.

<img src="../assets/specification/dimensions.png" alt="AIDIN Hand Gen2 정면과 측면 외형 치수, 단위 mm" width="900">

| 항목 | 값 |
|---|---|
| 자유도(손) | 21(능동 관절 16, 수동 관절 5) |
| 자유도(손가락) | 엄지 4, 네 손가락 각 3 |
| 손끝 힘 | 23 N |
| 가반하중 | 28 kg |
| 관절 속도 | 140°/s |
| 크기 | 220 × 95 × 75.5 mm |
| 무게 | 1.25 kg |
| 촉각 센서 | taxel 143개(손가락 85개, 손바닥 58개) |
| 촉각 센서 수신 주기 | 100 Hz |
| 통신 | CAN FD |
| 제어 주기 | 500 Hz |
| 장착 규격 | ISO 9409-1-50-4-M6 |
| 모델 | `HandModel::Gen2`, `HandModel::Gen2B` |

`HandModel::Gen2B`는 로봇 핸드를 납품할 때 따로 안내하며, 그 외에는 `HandModel::Gen2`를 씁니다.

## 2. 관절과 액추에이터

### 2.1 전체 관절

수동 관절(passive joint) `joint4`를 포함한 관절은 21개입니다. 다음 그림은 모든 관절이 0 rad인 양손에서 관절의 인덱스와 + 회전
방향입니다. 회전 방향은 검지에만 그렸고, 중지·약지·소지는 검지와 같습니다.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/specification/joint_index_dark.svg">
  <img src="../assets/specification/joint_index.svg" alt="AIDIN Hand Gen2 관절 인덱스와 회전 방향">
</picture>

| 관절 이름 | 관절 운동 | 인덱스 |
|---|---|---|
| `thumb_joint0` | CMC 회전 | 0 |
| `thumb_joint1` | CMC 굴곡/신전 | 1 |
| `thumb_joint2` | CMC 외전/내전 | 2 |
| `thumb_joint3` | MCP 굴곡/신전 | 3 |
| `thumb_joint4` | IP 굴곡/신전 | 4 |
| `index_joint1` | MCP 외전/내전 | 5 |
| `index_joint2` | MCP 굴곡/신전 | 6 |
| `index_joint3` | PIP 굴곡/신전 | 7 |
| `index_joint4` | DIP 굴곡/신전 | 8 |
| `middle_joint1` | MCP 외전/내전 | 9 |
| `middle_joint2` | MCP 굴곡/신전 | 10 |
| `middle_joint3` | PIP 굴곡/신전 | 11 |
| `middle_joint4` | DIP 굴곡/신전 | 12 |
| `ring_joint1` | MCP 외전/내전 | 13 |
| `ring_joint2` | MCP 굴곡/신전 | 14 |
| `ring_joint3` | PIP 굴곡/신전 | 15 |
| `ring_joint4` | DIP 굴곡/신전 | 16 |
| `baby_joint1` | MCP 외전/내전 | 17 |
| `baby_joint2` | MCP 굴곡/신전 | 18 |
| `baby_joint3` | PIP 굴곡/신전 | 19 |
| `baby_joint4` | DIP 굴곡/신전 | 20 |

엄지의 CMC는 3축으로 `thumb_joint0`·`thumb_joint1`·`thumb_joint2`가 각각 다른 축을 맡습니다. 네
손가락(검지·중지·약지·소지)과 달리 엄지는 `joint1`이 굴곡, `joint2`가 외전입니다.

### 2.2 능동 관절

수동 관절 `joint4`를 뺀 능동 관절(active joint)은 16개입니다. 다음 그림은 같은 자세에서 능동 관절의 인덱스입니다.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/specification/active_joint_index_dark.svg">
  <img src="../assets/specification/active_joint_index.svg" alt="AIDIN Hand Gen2 능동 관절 인덱스와 회전 방향">
</picture>

| 능동 관절 이름 | 인덱스 |
|---|---|
| `thumb_joint0` | 0 |
| `thumb_joint1` | 1 |
| `thumb_joint2` | 2 |
| `thumb_joint3` | 3 |
| `index_joint1` | 4 |
| `index_joint2` | 5 |
| `index_joint3` | 6 |
| `middle_joint1` | 7 |
| `middle_joint2` | 8 |
| `middle_joint3` | 9 |
| `ring_joint1` | 10 |
| `ring_joint2` | 11 |
| `ring_joint3` | 12 |
| `baby_joint1` | 13 |
| `baby_joint2` | 14 |
| `baby_joint3` | 15 |

### 2.3 액추에이터

액추에이터는 16개이고, 손가락 순서는 능동 관절과 같습니다.

| 액추에이터 이름 | 인덱스 |
|---|---|
| `thumb_actuator0` | 0 |
| `thumb_actuator1` | 1 |
| `thumb_actuator2` | 2 |
| `thumb_actuator3` | 3 |
| `index_actuator1` | 4 |
| `index_actuator2` | 5 |
| `index_actuator3` | 6 |
| `middle_actuator1` | 7 |
| `middle_actuator2` | 8 |
| `middle_actuator3` | 9 |
| `ring_actuator1` | 10 |
| `ring_actuator2` | 11 |
| `ring_actuator3` | 12 |
| `baby_actuator1` | 13 |
| `baby_actuator2` | 14 |
| `baby_actuator3` | 15 |

액추에이터는 링키지 메커니즘으로 손가락을 움직이므로 관절과 일대일로 대응하지 않습니다.

## 3. 촉각 센서

그림의 번호 하나가 taxel 하나입니다. 다음 그림은 양손을 손바닥 쪽에서 본 모습입니다.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/specification/tactile_area_dark.svg">
  <img src="../assets/specification/tactile_area.svg" alt="AIDIN Hand Gen2 촉각 영역별 taxel 번호">
</picture>

그림 번호가 영역 안의 인덱스이며, 영역마다 0부터 셉니다. 손바닥은 taxel 58개가 한 영역이며, 그림의 괄호선이 손바닥 번호 0~57의 범위입니다.

| 촉각 영역 이름 | 인덱스 |
|---|---|
| 엄지(`TactileArea::Thumb`) | 0~16 |
| 검지(`TactileArea::Index`) | 0~16 |
| 중지(`TactileArea::Middle`) | 0~16 |
| 약지(`TactileArea::Ring`) | 0~16 |
| 소지(`TactileArea::Baby`) | 0~16 |
| 손바닥(`TactileArea::Palm`) | 0~57 |

검지의 7번 taxel은 `state.tactile[TactileArea::Index][7]`입니다.
