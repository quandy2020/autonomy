/*
 * Copyright 2026 The Openbot Authors
 *
 * Time-optimal trajectory generation (Kunz–Stilman style).
 */

#pragma once

#include <automsgs/msgs/trajectory_msgs/joint_trajectory.pb.h>

#include "automanip/proto/time_parameterization_options.pb.h"

namespace automanip {
namespace planner {
class MotionPlanRequest;
}  // namespace planner

namespace trajectory {

/** @brief Proto options for time parameterization (alias for callers). */
using TimeParameterizationOptions =
    ::automanip::proto::TimeParameterizationOptions;

/**
 * @brief Resolve model and request limits in trajectory joint order.
 * @param[in] request Motion limits, scales and optional robot model.
 * @param[in] path Joint names defining the vector order.
 * @param[out] options Resolved limits, unchanged on failure.
 * @return False for invalid limits, scales or missing joint names.
 */
bool ResolveTimingOptions(
    const planner::MotionPlanRequest& request,
    const automsgs::msgs::trajectory_msgs::JointTrajectory& path,
    TimeParameterizationOptions* options);

/**
 * @brief Kunz–Stilman time-optimal trajectory generation: rewrite time_from_start
 *        under maximum velocity / acceleration. Moving paths discard old
 *        derivatives before subsequent smoothing.
 */
bool ApplyTimeOptimalTrajectoryGeneration(
    automsgs::msgs::trajectory_msgs::JointTrajectory* trajectory,
    const TimeParameterizationOptions& options);

/** @brief Sample a zero-based TOTG path with bounded C2 quintics.
 * Preserves knot positions. Rejects nonzero input derivatives and leaves
 * the trajectory unchanged on failure.
 */
bool ApplyQuinticTimeScaling(
    automsgs::msgs::trajectory_msgs::JointTrajectory* trajectory,
    const planner::MotionPlanRequest& request);

/**
 * @brief Smooth with Ruckig while retaining waypoint positions.
 * @param[in,out] trajectory Path with optional timestamps and derivatives.
 * @param[in] options Scalar limits or one limit per trajectory joint.
 * @return False without modifying the path when Ruckig is unavailable, inputs
 *         are invalid, the solver fails, or the path would overshoot.
 */
bool ApplyRuckigTrajectorySmoothing(
    automsgs::msgs::trajectory_msgs::JointTrajectory* trajectory,
    const TimeParameterizationOptions& options);

/** @brief Ruckig smooth with default TimeParameterizationOptions. */
bool ApplyRuckigTrajectorySmoothing(
    automsgs::msgs::trajectory_msgs::JointTrajectory* trajectory);

}  // namespace trajectory
}  // namespace automanip
