/*
 * Copyright 2026 The Openbot Authors
 *
 * Shared seed / CHOMP / STOMP optimize helpers.
 */

#pragma once

#include <Eigen/Core>
#include <random>
#include <string>

#include <automsgs/msgs/trajectory_msgs/joint_trajectory.pb.h>

#include "automanip/common/planner_interface.hpp"
#include "automanip/planner/chomp/chomp_params.hpp"
#include "automanip/planner/stomp/stomp_params.hpp"

namespace automanip {
namespace utils {

/** @brief Cartesian variation of the arc-length weighted obstacle integral. */
Eigen::Vector3d ChompObstacleGradient(
    const Eigen::Vector3d& velocity, const Eigen::Vector3d& acceleration,
    double potential, const Eigen::Vector3d& potential_gradient);

/** @brief Optimize with a shared deadline across recovery attempts. */
proto::MotionPlanResponse PlanOptimized(const planner::MotionPlanRequest& request,
                                        planner::ChompParams params);
proto::MotionPlanResponse PlanOptimized(const planner::MotionPlanRequest& request,
                                        planner::StompParams params);

automsgs::msgs::trajectory_msgs::JointTrajectory InterpolateSeedTrajectory(
    const planner::MotionPlanRequest& request, int waypoints,
    const std::string& method = "linear");

automsgs::msgs::trajectory_msgs::JointTrajectory PerturbSeed(
    const automsgs::msgs::trajectory_msgs::JointTrajectory& seed,
    std::mt19937* rng, double scale = 0.15);

void ClampTrajectory(const planner::MotionPlanRequest& request,
                     automsgs::msgs::trajectory_msgs::JointTrajectory* traj);

automsgs::msgs::trajectory_msgs::JointTrajectory ChompOptimize(
    const planner::MotionPlanRequest& request,
    automsgs::msgs::trajectory_msgs::JointTrajectory traj,
    const planner::ChompParams& params);

automsgs::msgs::trajectory_msgs::JointTrajectory ChompPolish(
    const planner::MotionPlanRequest& request,
    automsgs::msgs::trajectory_msgs::JointTrajectory traj, int iters);

automsgs::msgs::trajectory_msgs::JointTrajectory StompOptimize(
    const planner::MotionPlanRequest& request,
    automsgs::msgs::trajectory_msgs::JointTrajectory seed,
    const planner::StompParams& params);

}  // namespace utils

/** @brief Historical alias used by CHOMP/STOMP planners. */
namespace trajopt = utils;

}  // namespace automanip
