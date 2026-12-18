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

}  // namespace trajectory
}  // namespace automanip
