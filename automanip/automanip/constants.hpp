/*
 * Copyright 2026 The Openbot Authors
 */

#pragma once

#include <cstdint>

namespace automanip {

/** @brief Default topic for arm joint-trajectory commands. */
constexpr char kJointTrajectoryTopic[] = "/arm_controller/joint_trajectory";

/** @brief Default measured joint-state topic. */
constexpr char kJointStatesTopic[] = "/joint_states";

/** @brief Bool: hardware (or loopback) joint feedback is fresh. */
constexpr char kReadyTopic[] = "/automanip/ready";

/** @brief Default action name for manipulation move goals. */
constexpr char kManipulationAction[] = "/automanip/move";

/** @brief Default PointCloud2 topic for occupancy updates. */
constexpr char kPointCloudTopic[] = "/camera/depth/points";

/** @brief Default OctomapWithPose topic. */
constexpr char kOctomapTopic[] = "/octomap_binary";

/** @brief Default servo joint command topic (single-point trajectories). */
constexpr char kServoJointCommandTopic[] = "/servo_server/delta_joint_cmds";

/** @brief Default Cartesian twist command topic for CartesianServoNode. */
constexpr char kServoTwistCommandTopic[] = "/servo_server/delta_twist_cmds";

/** @brief Default Cartesian pose command topic for CartesianServoNode. */
constexpr char kServoPoseCommandTopic[] = "/servo_server/pose_target_cmds";

/** @brief Default joint-jog command topic for CartesianServoNode. */
constexpr char kServoJointJogCommandTopic[] = "/servo_server/delta_joint_jog_cmds";

/** @brief Int32 CommandType switch: 0=automsgs::msgs::geometry_msgs::Twist, 1=automsgs::msgs::control_msgs::JointJog, 2=automsgs::msgs::geometry_msgs::Pose. */
constexpr char kServoCommandTypeTopic[] = "/servo_server/command_type";

/** @brief Int32 CartesianServoStatus publish topic. */
constexpr char kServoStatusTopic[] = "/servo_server/status";

/** @brief Float64MultiArray effort feedforward to hardware (Nm). */
constexpr char kEffortCommandTopic[] = "/arm_controller/effort_command";

/** @brief JointTrajectory display topic (MoveIt DisplayMotionPath analogue). */
constexpr char kDisplayMotionPathTopic[] = "/automanip/display_planned_path";

/** @brief Action / MotionPlanResponse protocol revision. */
constexpr std::uint32_t kProtocolVersion = 1;

}  // namespace automanip
