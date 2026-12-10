[← AIDIN Hand Gen2 SDK](../../README.md) | English | [한국어](../ko/01_specification.md)

# Specification

The hardware specification of the AIDIN Hand Gen2.

## Contents

&nbsp;&nbsp;[**1. Key specifications**](#1-key-specifications)<br>
&nbsp;&nbsp;[**2. Joints and actuators**](#2-joints-and-actuators)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[2.1 All joints](#21-all-joints)<br>
&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[2.2 Active joints](#22-active-joints)<br>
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

### 2.1 All joints

The hand has 21 joints, including the passive `joint4`. The figure shows the index of each joint and the positive
rotation directions of both hands with every joint at 0 rad. The rotation directions are drawn on the index finger
only, and the middle, ring and baby fingers match it.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/specification/joint_index_dark.svg">
  <img src="../assets/specification/joint_index.svg" alt="AIDIN Hand Gen2 joint indexes and rotation directions">
</picture>

| Index | Joint |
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

### 2.2 Active joints

The hand has 16 active joints, excluding the passive `joint4`. The figure shows the index of each active joint in the
same pose.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/specification/active_joint_index_dark.svg">
  <img src="../assets/specification/active_joint_index.svg" alt="AIDIN Hand Gen2 active joint indexes and rotation directions">
</picture>

| Index | Active joint |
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

### 2.3 Actuators

The hand has 16 actuators, and their finger order matches the active joints.

| Index | Actuator |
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

The actuators move the fingers through a linkage mechanism, so they do not map one to one to the joints.

## 3. Tactile sensors

Each number in the figure is one taxel. The figure shows both hands from the
palm side. The thumb is set upright beside the hand so its
sensors face you.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../assets/specification/tactile_area_dark.svg">
  <img src="../assets/specification/tactile_area.svg" alt="AIDIN Hand Gen2 taxel numbers by tactile area">
</picture>

The figure numbers count from 0 in each area. The palm is one area of 58 taxels, and the bracket in the figure
spans its numbers 0~57.

| Area | Number |
|---|---|
| thumb | 0~16 |
| index | 0~16 |
| middle | 0~16 |
| ring | 0~16 |
| baby | 0~16 |
| palm | 0~57 |
