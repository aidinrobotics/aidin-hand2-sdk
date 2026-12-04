[← AIDIN Hand Gen2 SDK](../../README.md) | English | [한국어](../ko/01_specification.md)

# Specification

The hardware specification of the AIDIN Hand Gen2.

## Contents

&nbsp;&nbsp;[**1. Key specifications**](#1-key-specifications)<br>
&nbsp;&nbsp;[**2. Joints and actuators**](#2-joints-and-actuators)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[2.1 Active joints](#21-active-joints)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[2.2 All joints](#22-all-joints)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[2.3 Actuators](#23-actuators)<br>
&nbsp;&nbsp;[**3. Tactile sensors**](#3-tactile-sensors)

## 1. Key specifications

The figure shows the external dimensions in front and side views. All dimensions are in mm.
The overall width is 243.5 mm with the thumb extended as shown.

<img src="../assets/specification/dimensions.png" alt="AIDIN Hand Gen2 front and side dimensions in mm" width="900">

| Item | Value |
|---|---|
| Degrees of freedom (hand) | 21 DoF (16 active, 5 passive) |
| Degrees of freedom (finger) | thumb 4 DoF, finger 3 DoF |
| Fingertip force | 23 N |
| Payload | 28 kg |
| Joint speed | 140°/s |
| Size | 220 × 95 × 75.5 mm |
| Weight | 1.25 kg |
| Tactile sensor | 143 EA (finger 85 EA, palm 58 EA) |
| Tactile sampling rate | 100 Hz |
| Communication | CAN FD |
| Control rate | 500 Hz |
| Mount | ISO 9409-1-50-4-M6 |
| Model | `HandModel::Gen2`, `HandModel::Gen2B` |

`HandModel::Gen2B` is announced separately when the robot hand is delivered. Use `HandModel::Gen2`
otherwise.

## 2. Joints and actuators

[`HandDescription`](07_cpp_api_reference/types_description.md#handdescription) sets the length and order of every
array that the SDK API takes or returns. Read `HandDescription` with
[`get_description()`](07_cpp_api_reference/hand.md#handget_description) of `Hand`. The `active_joint_count`,
`joint_count` and `actuator_count` fields hold the lengths, and the `joint_names` and `actuator_names` fields hold
the names in array order. The tables below hold the values of `HandModel::Gen2` and `HandModel::Gen2B`, and the two
models have the same array lengths and orders.

### 2.1 Active joints

The joint arrays of commands and controller settings hold the 16 active joints. The four thumb
joints come first, followed by three each for the index, middle, ring and baby fingers. The figure shows the
array index of each active joint and the positive rotation directions of both hands with every joint at 0 rad.
The passive joints have no number, because the command arrays do not hold them. The rotation directions are drawn
on the index finger only, and the middle, ring and baby fingers match it.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/specification/active_joint_index_dark.svg">
  <img src="../assets/specification/active_joint_index.svg" alt="AIDIN Hand Gen2 active joint array indexes and rotation directions">
</picture>

The index in the table is the array position.

| Array index | Active joint |
|---|---|
| 0~3 | `thumb_joint0`~`thumb_joint3` |
| 4~6 | `index_joint1`~`index_joint3` |
| 7~9 | `middle_joint1`~`middle_joint3` |
| 10~12 | `ring_joint1`~`ring_joint3` |
| 13~15 | `baby_joint1`~`baby_joint3` |

### 2.2 All joints

The joint array that includes the passive `joint4` has 21 entries. The `joints` field of
[`HandState`](07_cpp_api_reference/types_state.md#handstate) follows this order. The figure shows the joint array
index in the same pose, and the dotted chips are the passive joints.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/specification/joint_index_dark.svg">
  <img src="../assets/specification/joint_index.svg" alt="AIDIN Hand Gen2 joint array indexes and rotation directions">
</picture>

The table maps each joint array index to its active joint index.

| Array index | Joint | Active joint index |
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

### 2.3 Actuators

The actuator array has 16 entries, and its finger order matches the active joints.

| Array index | Actuator |
|---|---|
| 0~3 | `thumb_actuator0`~`thumb_actuator3` |
| 4~6 | `index_actuator1`~`index_actuator3` |
| 7~9 | `middle_actuator1`~`middle_actuator3` |
| 10~12 | `ring_actuator1`~`ring_actuator3` |
| 13~15 | `baby_actuator1`~`baby_actuator3` |

A joint and an actuator at the same index do not correspond one to one. The SDK converts values
between the two spaces with the kinematics ([6.6 Kinematics](06_cpp_usage_guide.md#6-kinematics)).

## 3. Tactile sensors

Each number in the figure is one taxel, a single sensing point. The figure shows both hands from the
palm side. The thumb is set upright beside the hand so its
pads face you.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/specification/tactile_dark.svg">
  <img src="../assets/specification/tactile.svg" alt="AIDIN Hand Gen2 tactile sensor numbers">
</picture>

The `tactile` field of [`HandState`](07_cpp_api_reference/types_state.md#handstate) holds the taxel values
by area, and a [`TactileArea`](07_cpp_api_reference/types_description.md#enum-tactilearea) value selects the
area. Each figure number is the index within its area. The palm is one area of 58 taxels, numbered 0~57
through palm1 upper, palm1 lower and palm2 in the figure.

The `tactile_areas` and `tactile_area_sizes` fields of
[`HandDescription`](07_cpp_api_reference/types_description.md#handdescription) list the areas and the number of
taxels in each. The table holds the values of `HandModel::Gen2` and `HandModel::Gen2B`.

| Area | Figure number | Code |
|---|---|---|
| thumb | 0~16 | `tactile[TactileArea::Thumb]` |
| index | 0~16 | `tactile[TactileArea::Index]` |
| middle | 0~16 | `tactile[TactileArea::Middle]` |
| ring | 0~16 | `tactile[TactileArea::Ring]` |
| baby | 0~16 | `tactile[TactileArea::Baby]` |
| palm | 0~57 | `tactile[TactileArea::Palm]` |

For example, taxel 7 of the index finger is `state.tactile[TactileArea::Index][7]`, and taxel 45 of the palm is
`state.tactile[TactileArea::Palm][45]`.

How to read the tactile values and handle the bias is in
[6.7.3 TactileState](06_cpp_usage_guide.md#73-tactilestate).
