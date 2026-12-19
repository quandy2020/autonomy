// Copyright 2026 The Openbot Authors
#pragma once

#include <automsgs/msgs/trajectory_msgs/joint_trajectory.pb.h>

#include <string>

#include "automanip/pipeline/motion_plan_request.hpp"

namespace automanip {
namespace trajectory {

/**
 * @brief Check an executable trajectory in its actual joint and time order.
 * @param[in] path Timed joint samples, including optional derivatives.
 * @param[in] request Model and scaled limits. Null checks only message
 * integrity.
 * @param[out] error Optional first failing waypoint, joint and reason.
 * @return False for malformed samples or violations of sampled motion limits.
 */
bool ValidateTimedTrajectory(
    const automsgs::msgs::trajectory_msgs::JointTrajectory& path,
    const planner::MotionPlanRequest* request = nullptr,
    std::string* error = nullptr);

/** @brief Fill missing feedforward using the same scene as effort validation. */
bool ApplyBiasTorques(automsgs::msgs::trajectory_msgs::JointTrajectory* path,
                      const planner::MotionPlanRequest& request,
                      std::string* error = nullptr);

/** @brief Compute full RNEA commands on a frozen execution scene. */
bool ApplyInverseDynamics(automsgs::msgs::trajectory_msgs::JointTrajectory* path,
                          const planner::MotionPlanRequest& request,
                          std::string* error = nullptr);

/** @brief Check inverse dynamics using the frozen scene and active payloads. */
bool ValidateEffortLimits(
    const automsgs::msgs::trajectory_msgs::JointTrajectory& path,
    const planner::MotionPlanRequest& request, std::string* error = nullptr);

/** @brief Plan-time effort validation with optional uniform retiming.
 * A failed attempt leaves the input trajectory unchanged.
 */
bool ApplyEffortLimits(automsgs::msgs::trajectory_msgs::JointTrajectory* path,
                       const planner::MotionPlanRequest& request,
                       std::string* error = nullptr);

}  // namespace trajectory
}  // namespace automanip
