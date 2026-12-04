// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <vector>

#include <aidin_hand2/export.hpp>
#include <aidin_hand2/types/description.hpp>

namespace aidin_hand2
{
// Angles in rad, actuators in encoder count, hand_model the HandConfig::hand_model of the hand
// Lengths follow get_description(hand_model), another input length throws E109
// The output overloads write into out, reusing its storage when it is already that long

// ---------------------------- Forward kinematics ----------------------------

// Actuator encoders to joint angles, actuator_count to joint_count
AIDIN_HAND2_EXPORT std::vector<double> fk_actuator_to_joint(HandModel hand_model, const std::vector<int>& encoder);
AIDIN_HAND2_EXPORT void fk_actuator_to_joint(HandModel hand_model, const std::vector<int>& encoder,
                                             std::vector<double>& joint);

// Actuator encoders to fingertip positions, actuator_count to task_count (not using)
AIDIN_HAND2_EXPORT std::vector<double> fk_actuator_to_task(HandModel hand_model, const std::vector<int>& encoder);
AIDIN_HAND2_EXPORT void fk_actuator_to_task(HandModel hand_model, const std::vector<int>& encoder,
                                            std::vector<double>& task);

// ---------------------------- Inverse kinematics ----------------------------

// Joint angles to actuator encoders, active_joint_count to actuator_count
AIDIN_HAND2_EXPORT std::vector<int> ik_joint_to_actuator(HandModel hand_model, const std::vector<double>& active_joint);
AIDIN_HAND2_EXPORT void ik_joint_to_actuator(HandModel hand_model, const std::vector<double>& active_joint,
                                             std::vector<int>& encoder);

// Fingertip positions to joint angles, task_count to active_joint_count (not using)
AIDIN_HAND2_EXPORT std::vector<double> ik_task_to_joint(HandModel hand_model, const std::vector<double>& task);
AIDIN_HAND2_EXPORT void ik_task_to_joint(HandModel hand_model, const std::vector<double>& task,
                                         std::vector<double>& active_joint);

// Thumb pose and fingertip positions to joint angles, oriented_task_count to active_joint_count (not using)
AIDIN_HAND2_EXPORT std::vector<double> ik_oriented_task_to_joint(HandModel hand_model,
                                                                 const std::vector<double>& oriented_task);
AIDIN_HAND2_EXPORT void ik_oriented_task_to_joint(HandModel hand_model, const std::vector<double>& oriented_task,
                                                  std::vector<double>& active_joint);

}  // namespace aidin_hand2
