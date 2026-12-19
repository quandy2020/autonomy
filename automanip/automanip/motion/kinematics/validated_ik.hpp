// Copyright 2026 The Openbot Authors
#pragma once

#include <functional>
#include <vector>

#include "automanip/common/kinematics_interface.hpp"
#include "automanip/pipeline/motion_plan_request.hpp"

namespace automanip {
namespace kinematics {

/** @brief Compare finite poses using the request's linear and angular IK
 * tolerances. */
bool PoseWithinTolerance(const planner::MotionPlanRequest& request,
                         const automsgs::msgs::geometry_msgs::Pose& actual,
                         const automsgs::msgs::geometry_msgs::Pose& target);

/**
 * @brief Check joint bounds, path constraints and the current collision scene.
 * @param[in] request Planning context with optional model and scene.
 * @param[in] state Candidate joint positions in group order.
 * @return Success or the reason this candidate is ineligible.
 */
ErrorCode CheckIKState(const planner::MotionPlanRequest& request,
                       const automsgs::msgs::sensor_msgs::JointState& state);

/**
 * @brief Minimize peak then L2 velocity-normalized travel among valid IK
 * candidates. Prefer joint limit margin then world clearance on ties.
 * @param[in] request Planning group, constraints, scene and tolerances.
 * @param[in] target Tip pose in the group's base frame.
 * @param[in] seed Previous configuration, also the reference for wraparound.
 * @param[in] timeout_seconds Shared search budget for all solver attempts.
 * @param[out] solution Accepted group positions, unchanged on failure.
 * @param[in] check_edge Optional transition check after endpoint validation.
 * @param[out] alternate Optional next-best validated state for backtracking.
 * Empty on success without a distinct alternative, unchanged on failure.
 * @param[out] alternatives Up to 16 ranked candidates excluding the winner.
 * @return Success, timeout or the reason the search rejected the solution.
 */
ErrorCode SearchValidIK(
    const planner::MotionPlanRequest& request,
    const automsgs::msgs::geometry_msgs::Pose& target,
    const automsgs::msgs::sensor_msgs::JointState& seed, double timeout_seconds,
    automsgs::msgs::sensor_msgs::JointState* solution,
    const std::function<ErrorCode(
        const automsgs::msgs::sensor_msgs::JointState&)>& check_edge = {},
    automsgs::msgs::sensor_msgs::JointState* alternate = nullptr,
    std::vector<automsgs::msgs::sensor_msgs::JointState>* alternatives =
        nullptr);

}  // namespace kinematics
}  // namespace automanip
