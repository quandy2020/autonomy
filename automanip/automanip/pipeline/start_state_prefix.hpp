/*
 * Copyright 2026 The Openbot Authors
 */

/**
 * @file start_state_prefix.hpp
 * @brief Helpers for MoveIt FixStartStateBounds / FixStartStateCollision
 * prefix waypoints.
 *
 * Pre-plan adapters record the start states they replaced in
 * MotionPlanRequest::start_state_prefixes, earliest first: FixStartStateBounds
 * stores the pre-clamp state, then FixStartStateCollision stores the state it
 * jiggled out of collision. The planned trajectory starts at the final
 * repaired state; the pipeline prepends all recorded prefixes as leading
 * waypoints so execution begins at the measured configuration. Downstream
 * collision and path-constraint checks skip those prefix waypoints and their
 * outgoing edges.
 */

#pragma once

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "automanip/model/continuous_joint_path.hpp"
#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/model/robot_model.hpp"
#include "automanip/pipeline/motion_plan_request.hpp"

namespace automanip {
namespace planner {

/**
 * @brief Align @p state to @p names.
 *
 * Named states are looked up by joint name; nameless states are assigned
 * positionally when their size matches @p names.
 * @return Empty state on missing, duplicate or non-finite positions.
 */
inline automsgs::msgs::sensor_msgs::JointState AlignStateToNames(
    const automsgs::msgs::sensor_msgs::JointState& state,
    const std::vector<std::string>& names) {
  if (names.empty()) return {};
  if (!state.name_size()) {
    if (state.position_size() != static_cast<int>(names.size())) return {};
    automsgs::msgs::sensor_msgs::JointState aligned;
    for (std::size_t i = 0; i < names.size(); ++i) {
      const double q = state.position(static_cast<int>(i));
      if (!std::isfinite(q)) return {};
      aligned.add_name(names[i]);
      aligned.add_position(q);
    }
    return aligned;
  }
  return GroupPositions(state, names);
}

/**
 * @brief Compare @p other with @p reference on the joints of @p reference.
 *
 * Named states are matched by joint name; nameless states are matched
 * positionally. Continuous joints compare modulo 2π.
 */
inline bool StatesMatchOn(
    const automsgs::msgs::sensor_msgs::JointState& reference,
    const automsgs::msgs::sensor_msgs::JointState& other,
    const model::RobotModel* robot_model, double tolerance) {
  if (reference.position_size() == 0) return false;
  automsgs::msgs::sensor_msgs::JointState a;
  automsgs::msgs::sensor_msgs::JointState b;
  if (reference.name_size()) {
    const std::vector<std::string> names(reference.name().begin(),
                                         reference.name().end());
    a = AlignStateToNames(reference, names);
    b = AlignStateToNames(other, names);
  } else if (other.name_size()) {
    const std::vector<std::string> names(other.name().begin(),
                                         other.name().end());
    a = AlignStateToNames(reference, names);
    b = AlignStateToNames(other, names);
  } else {
    if (reference.position_size() != other.position_size()) return false;
    a = reference;
    b = other;
  }
  if (!a.position_size() || !b.position_size()) return false;
  for (int j = 0; j < a.position_size(); ++j) {
    const double qa = a.position(j);
    double qb = b.position(j);
    if (!std::isfinite(qa) || !std::isfinite(qb)) return false;
    if (a.name_size() && model::IsContinuousJoint(robot_model, a.name(j)))
      qb = model::NearestAngle(qa, qb);
    if (std::abs(qa - qb) > tolerance) return false;
  }
  return true;
}

/** @brief True if trajectory point @p index matches @p prefix on its joints. */
inline bool PrefixMatchesPoint(
    const automsgs::msgs::sensor_msgs::JointState& prefix,
    const automsgs::msgs::trajectory_msgs::JointTrajectory& path, int index,
    const model::RobotModel* robot_model, double tolerance) {
  if (index < 0 || index >= path.points_size()) return false;
  const auto& point = path.points(index);
  const int n = point.positions_size();
  if (n == 0) return false;
  automsgs::msgs::sensor_msgs::JointState point_state;
  if (path.joint_names_size() == n) {
    for (int j = 0; j < n; ++j) point_state.add_name(path.joint_names(j));
  }
  for (int j = 0; j < n; ++j) {
    if (!std::isfinite(point.positions(j))) return false;
    point_state.add_position(point.positions(j));
  }
  if (point_state.name_size()) {
    const std::vector<std::string> names(point_state.name().begin(),
                                         point_state.name().end());
    const auto aligned = AlignStateToNames(prefix, names);
    if (!aligned.position_size()) return false;
    return StatesMatchOn(point_state, aligned, robot_model, tolerance);
  }
  if (prefix.position_size() != n) return false;
  return StatesMatchOn(point_state, prefix, robot_model, tolerance);
}

/**
 * @brief Number of leading waypoints matching start_state_prefixes in order.
 *
 * Retiming may collapse near-duplicate waypoints, so the count can be smaller
 * than start_state_prefixes.size() (an intermediate prefix folded into its
 * predecessor) or equal to the trajectory size (the repaired start folded into
 * the last prefix).
 */
inline int StartStatePrefixPointCount(
    const MotionPlanRequest& request,
    const automsgs::msgs::trajectory_msgs::JointTrajectory& path) {
  int count = 0;
  for (const auto& prefix : request.start_state_prefixes) {
    if (!PrefixMatchesPoint(prefix, path, count, request.model.get(), 1e-6))
      break;
    ++count;
  }
  return count;
}

/** @brief True if waypoint 0 is the earliest recorded start-state prefix. */
inline bool IsStartStatePrefixPoint(
    const MotionPlanRequest& request,
    const automsgs::msgs::trajectory_msgs::JointTrajectory& path) {
  return StartStatePrefixPointCount(request, path) > 0;
}

/**
 * @brief Return @p path without the recorded start-state prefixes.
 *
 * Collision and path-constraint validation must ignore the prefix waypoints
 * and their outgoing edges because the prefixes are, by construction, the
 * measured or intermediate states recorded before repair. When retiming
 * collapsed the repaired start into the prefixes, the single remaining point
 * is replaced by pb.start_state so validation still checks the repaired
 * configuration.
 */
inline automsgs::msgs::trajectory_msgs::JointTrajectory WithoutStartStatePrefix(
    const MotionPlanRequest& request,
    const automsgs::msgs::trajectory_msgs::JointTrajectory& path) {
  const int count = StartStatePrefixPointCount(request, path);
  if (count == 0) return path;
  if (count >= path.points_size()) {
    const auto& start = request.pb.start_state();
    if (start.position_size() == 0) return path;
    automsgs::msgs::sensor_msgs::JointState aligned;
    const int n = path.points(0).positions_size();
    if (path.joint_names_size() == n) {
      const std::vector<std::string> names(path.joint_names().begin(),
                                           path.joint_names().end());
      aligned = AlignStateToNames(start, names);
    } else if (start.position_size() == n) {
      aligned = start;
    }
    if (!aligned.position_size()) return path;
    automsgs::msgs::trajectory_msgs::JointTrajectory single;
    *single.mutable_header() = path.header();
    *single.mutable_joint_names() = path.joint_names();
    auto* point = single.add_points();
    for (double q : aligned.position()) point->add_positions(q);
    SetDurationSeconds(0.0, point->mutable_time_from_start());
    return single;
  }
  automsgs::msgs::trajectory_msgs::JointTrajectory trimmed;
  *trimmed.mutable_header() = path.header();
  *trimmed.mutable_joint_names() = path.joint_names();
  const double t0 = GetTrajectoryPointTimeSeconds(path, count - 1);
  for (int i = count; i < path.points_size(); ++i) {
    *trimmed.add_points() = path.points(i);
    const double t = std::max(0.0, GetTrajectoryPointTimeSeconds(path, i) - t0);
    SetDurationSeconds(
        t, trimmed.mutable_points(i - count)->mutable_time_from_start());
  }
  return trimmed;
}

namespace detail {

/**
 * @brief Prepend one @p prefix as waypoint 0.
 *
 * Mirrors MoveIt RobotTrajectory::addPrefixWayPoint: the prefix is stamped at
 * t=0 and existing waypoints are shifted by
 * dt = min(start_state_max_dt, average segment duration). The prefix carries
 * positions only; retiming fills derivatives for the whole trajectory.
 */
inline bool PrependSingleStartStatePrefix(
    const MotionPlanRequest& request,
    const automsgs::msgs::sensor_msgs::JointState& prefix,
    automsgs::msgs::trajectory_msgs::JointTrajectory* path) {
  if (!path || path->points_size() == 0) return false;
  const int n = path->points(0).positions_size();
  if (n == 0) return false;
  // Align the prefix to the trajectory joint order.
  automsgs::msgs::sensor_msgs::JointState aligned;
  if (path->joint_names_size() == n) {
    const std::vector<std::string> names(path->joint_names().begin(),
                                         path->joint_names().end());
    aligned = AlignStateToNames(prefix, names);
  } else if (prefix.position_size() == n) {
    aligned = prefix;
  }
  if (!aligned.position_size()) return false;

  const int count = path->points_size();
  const double total = GetTrajectoryPointTimeSeconds(*path, count - 1);
  double average = 0.0;
  if (count > 1) {
    const double first = GetTrajectoryPointTimeSeconds(*path, 0);
    average = first == 0.0 ? total / (count - 1) : total / count;
  }
  const double max_dt = std::isfinite(request.start_state_max_dt) &&
                                request.start_state_max_dt > 0.0
                            ? request.start_state_max_dt
                            : 0.5;
  const double dt = std::max(0.0, std::min(max_dt, average));

  automsgs::msgs::trajectory_msgs::JointTrajectory prefixed;
  *prefixed.mutable_header() = path->header();
  *prefixed.mutable_joint_names() = path->joint_names();
  auto* first = prefixed.add_points();
  for (double q : aligned.position()) first->add_positions(q);
  SetDurationSeconds(0.0, first->mutable_time_from_start());
  for (int i = 0; i < count; ++i) {
    auto* point = prefixed.add_points();
    *point = path->points(i);
    const double old_time = GetTrajectoryPointTimeSeconds(*path, i);
    SetDurationSeconds(old_time + dt, point->mutable_time_from_start());
  }
  path->Swap(&prefixed);
  return true;
}

}  // namespace detail

/**
 * @brief Prepend @p request.start_state_prefixes as leading waypoints.
 *
 * Mirrors MoveIt's nested FixStartStateBounds -> FixStartStateCollision
 * adapters, each of which calls RobotTrajectory::addPrefixWayPoint on the
 * trajectory returned by its inner adapter. Prefixes are stored earliest
 * first, so they are prepended from the latest back to the earliest; each
 * prepend stamps the new waypoint at t=0 and shifts existing waypoints by
 * dt = min(start_state_max_dt, average segment duration).
 *
 * @return false only when the trajectory is empty or a prefix cannot be
 * aligned to the trajectory joint order.
 */
inline bool PrependStartStatePrefixes(
    const MotionPlanRequest& request,
    automsgs::msgs::trajectory_msgs::JointTrajectory* path) {
  if (!path || path->points_size() == 0) return false;
  if (request.start_state_prefixes.empty()) return true;
  if (StartStatePrefixPointCount(request, *path) ==
      static_cast<int>(request.start_state_prefixes.size()))
    return true;
  for (auto it = request.start_state_prefixes.rbegin();
       it != request.start_state_prefixes.rend(); ++it) {
    if (!detail::PrependSingleStartStatePrefix(request, *it, path))
      return false;
  }
  return true;
}

}  // namespace planner
}  // namespace automanip
