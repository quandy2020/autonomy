/*
 * Copyright 2026 The Openbot Authors
 */

/**
 * @file joint_state_utilities.hpp
 * @brief Helpers for automsgs JointState / JointTrajectory (no parallel POD).
 */

#pragma once

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include <google/protobuf/repeated_field.h>

#include <automsgs/msgs/builtin_interfaces/duration.pb.h>
#include <automsgs/msgs/geometry_msgs/pose.pb.h>
#include <automsgs/msgs/sensor_msgs/joint_state.pb.h>
#include <automsgs/msgs/trajectory_msgs/joint_trajectory.pb.h>
#include <automsgs/msgs/trajectory_msgs/joint_trajectory_point.pb.h>

namespace automanip {

/**
 * @brief Convert Duration to seconds.
 * @param[in] duration builtin_interfaces/Duration.
 * @return Time in seconds (sec + nanosec·1e-9).
 */
inline double GetDurationSeconds(
    const automsgs::msgs::builtin_interfaces::Duration& duration) {
  return static_cast<double>(duration.sec()) +
         static_cast<double>(duration.nanosec()) * 1e-9;
}

/**
 * @brief Write seconds into a Duration message.
 * @param[in] seconds Time in seconds.
 * @param[out] duration Target Duration (no-op if null).
 */
inline void SetDurationSeconds(
    double seconds, automsgs::msgs::builtin_interfaces::Duration* duration) {
  if (!duration) {
    return;
  }
  const int64_t sec = static_cast<int64_t>(seconds);
  const int32_t nanosec =
      static_cast<int32_t>((seconds - static_cast<double>(sec)) * 1e9);
  duration->set_sec(sec);
  duration->set_nanosec(nanosec);
}

/**
 * @brief Number of position degrees of freedom in a joint state.
 * @param[in] state sensor_msgs/JointState.
 * @return Size of the position field.
 */
inline int GetJointStateDegreesOfFreedom(
    const automsgs::msgs::sensor_msgs::JointState& state) {
  return state.position_size();
}

/**
 * @brief Assign names and positions from vectors (clears velocity/effort).
 * @param[out] state Target JointState (no-op if null).
 * @param[in] names Joint names.
 * @param[in] positions Joint positions (same order as @p names).
 */
inline void SetJointState(automsgs::msgs::sensor_msgs::JointState* state,
                          const std::vector<std::string>& names,
                          const std::vector<double>& positions) {
  if (!state) {
    return;
  }
  state->clear_name();
  state->clear_position();
  state->clear_velocity();
  state->clear_effort();
  for (const auto& n : names) {
    state->add_name(n);
  }
  for (double q : positions) {
    state->add_position(q);
  }
}

/**
 * @brief Resize position to @p dof (pads with 0 or truncates).
 * @param[in,out] state Target JointState (no-op if null or @p dof < 0).
 * @param[in] dof Desired position length.
 */
inline void ResizeJointState(automsgs::msgs::sensor_msgs::JointState* state,
                             int dof) {
  if (!state || dof < 0) {
    return;
  }
  while (state->position_size() < dof) {
    state->add_position(0.0);
  }
  while (state->position_size() > dof) {
    state->mutable_position()->RemoveLast();
  }
}

/**
 * @brief Copy joint names from trajectory header onto a joint state.
 * @param[in] traj Source trajectory (joint_names).
 * @param[out] state Target JointState (no-op if null); position unchanged.
 */
inline void CopyTrajectoryJointNames(
    const automsgs::msgs::trajectory_msgs::JointTrajectory& traj,
    automsgs::msgs::sensor_msgs::JointState* state) {
  if (!state) {
    return;
  }
  state->clear_name();
  for (const auto& n : traj.joint_names()) {
    state->add_name(n);
  }
}

/**
 * @brief Build a JointState from a trajectory point + joint_names.
 * @param[in] traj Source trajectory.
 * @param[in] point_index Index into traj.points (OOB → names only).
 * @return JointState with names and, when in range, position/velocity/effort.
 */
inline automsgs::msgs::sensor_msgs::JointState MakeJointStateFromPoint(
    const automsgs::msgs::trajectory_msgs::JointTrajectory& traj,
    int point_index) {
  automsgs::msgs::sensor_msgs::JointState state;
  CopyTrajectoryJointNames(traj, &state);
  if (point_index < 0 || point_index >= traj.points_size()) {
    return state;
  }
  const auto& pt = traj.points(point_index);
  state.clear_position();
  for (double q : pt.positions()) {
    state.add_position(q);
  }
  state.clear_velocity();
  for (double v : pt.velocities()) {
    state.add_velocity(v);
  }
  state.clear_effort();
  for (double e : pt.effort()) {
    state.add_effort(e);
  }
  return state;
}

/**
 * @brief Append a waypoint (positions) to trajectory; copies names if empty.
 * @param[in,out] traj Target trajectory (no-op / nullptr if null).
 * @param[in] state Waypoint positions (and optional velocity/effort).
 * @param[in] time_from_start_s Stamp of the new point in seconds.
 * @return Pointer to the added point, or nullptr if @p traj is null.
 */
inline automsgs::msgs::trajectory_msgs::JointTrajectoryPoint* AddTrajectoryPoint(
    automsgs::msgs::trajectory_msgs::JointTrajectory* traj,
    const automsgs::msgs::sensor_msgs::JointState& state,
    double time_from_start_s) {
  if (!traj) {
    return nullptr;
  }
  if (traj->joint_names_size() == 0) {
    for (const auto& n : state.name()) {
      traj->add_joint_names(n);
    }
  }
  auto* pt = traj->add_points();
  for (double q : state.position()) {
    pt->add_positions(q);
  }
  for (double v : state.velocity()) {
    pt->add_velocities(v);
  }
  for (double e : state.effort()) {
    pt->add_effort(e);
  }
  SetDurationSeconds(time_from_start_s, pt->mutable_time_from_start());
  return pt;
}

/**
 * @brief time_from_start of trajectory point @p point_index in seconds.
 * @param[in] traj Source trajectory.
 * @param[in] point_index Point index.
 * @return Seconds, or 0 if @p point_index is out of range.
 */
inline double GetTrajectoryPointTimeSeconds(
    const automsgs::msgs::trajectory_msgs::JointTrajectory& traj,
    int point_index) {
  if (point_index < 0 || point_index >= traj.points_size()) {
    return 0.0;
  }
  return GetDurationSeconds(traj.points(point_index).time_from_start());
}

/**
 * @brief Set geometry_msgs Pose translation + quaternion.
 * @param[out] pose Target pose (no-op if null).
 * @param[in] x Translation x (m).
 * @param[in] y Translation y (m).
 * @param[in] z Translation z (m).
 * @param[in] qx Orientation x.
 * @param[in] qy Orientation y.
 * @param[in] qz Orientation z.
 * @param[in] qw Orientation w.
 */
inline void SetPose(automsgs::msgs::geometry_msgs::Pose* pose, double x,
                    double y, double z, double qx, double qy, double qz,
                    double qw) {
  if (!pose) {
    return;
  }
  pose->mutable_position()->set_x(x);
  pose->mutable_position()->set_y(y);
  pose->mutable_position()->set_z(z);
  pose->mutable_orientation()->set_x(qx);
  pose->mutable_orientation()->set_y(qy);
  pose->mutable_orientation()->set_z(qz);
  pose->mutable_orientation()->set_w(qw);
}

/**
 * @brief Identity pose (origin, quaternion w=1).
 * @return Pose at (0,0,0) with identity orientation.
 */
inline automsgs::msgs::geometry_msgs::Pose MakeIdentityPose() {
  automsgs::msgs::geometry_msgs::Pose pose;
  SetPose(&pose, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0);
  return pose;
}

/**
 * @brief Select measured positions in model order, ignoring other groups.
 * @return Empty state for missing, duplicate or nonfinite group positions.
 */
inline automsgs::msgs::sensor_msgs::JointState GroupPositions(
    const automsgs::msgs::sensor_msgs::JointState& sample,
    const std::vector<std::string>& names) {
  automsgs::msgs::sensor_msgs::JointState result;
  if (sample.name_size() != sample.position_size()) return {};
  for (const auto& name : names) {
    int index = -1;
    for (int i = 0; i < sample.name_size(); ++i) {
      if (sample.name(i) != name) continue;
      if (index != -1) return {};
      index = i;
    }
    if (index < 0 || !std::isfinite(sample.position(index))) return {};
    result.add_name(name);
    result.add_position(sample.position(index));
  }
  return result;
}

/**
 * @brief Subdivide a raw joint-space edge while retaining existing sample
 * nodes.
 * @param[in] from Start positions in command order.
 * @param[in] to End positions in the same order, already unwrapped.
 * @param[in] minimum Minimum number of equal segments.
 * @return Segment count, or zero for malformed or excessively large edges.
 *
 * Without joint type metadata use the stricter Cartesian sampling increment
 * (0.005 m or rad). This is a discrete check, not swept-volume detection.
 */
inline int JointEdgeSegments(
    const google::protobuf::RepeatedField<double>& from,
    const google::protobuf::RepeatedField<double>& to, int minimum) {
  constexpr int max_segments = 100000;
  if (from.empty() || from.size() != to.size() || minimum < 1 ||
      minimum > max_segments)
    return 0;
  double travel = 0;
  for (int j = 0; j < from.size(); ++j) {
    const double delta = std::abs(to.Get(j) - from.Get(j));
    if (!std::isfinite(delta)) return 0;
    travel = std::max(travel, delta);
  }
  const double multiple = std::max(1.0, std::ceil(travel / (0.005 * minimum)));
  if (multiple > max_segments / minimum) return 0;
  return minimum * static_cast<int>(multiple);
}

/** @brief Keep inactive joints at measured positions for full-tree FK. */
inline automsgs::msgs::sensor_msgs::JointState WithOtherJointPositions(
    const automsgs::msgs::sensor_msgs::JointState& group,
    const automsgs::msgs::sensor_msgs::JointState& reference) {
  auto result = group;
  if (!group.name_size() || reference.name_size() != reference.position_size())
    return result;
  for (int i = 0; i < reference.name_size(); ++i) {
    const auto& name = reference.name(i);
    if (std::find(result.name().begin(), result.name().end(), name) !=
        result.name().end())
      continue;
    result.add_name(name);
    result.add_position(reference.position(i));
    result.clear_velocity();
    result.clear_effort();
  }
  return result;
}

/** @brief Align named planning endpoints before index-based interpolation.
 * @return False for mismatched, duplicate or incomplete joint sets.
 */
inline bool AlignGoalPositions(
    const automsgs::msgs::sensor_msgs::JointState& start,
    automsgs::msgs::sensor_msgs::JointState* goal) {
  if (!goal || !start.position_size() ||
      start.position_size() != goal->position_size()) return false;
  for (int i = 0; i < start.position_size(); ++i) {
    if (!std::isfinite(start.position(i)) || !std::isfinite(goal->position(i)))
      return false;
  }
  const auto& named = start.name_size() ? start : *goal;
  if (!named.name_size()) return true;
  const std::vector<std::string> names(named.name().begin(), named.name().end());
  for (const auto& name : names) {
    if (name.empty()) return false;
  }
  if (!GroupPositions(named, names).position_size()) return false;
  // A nameless endpoint follows the other endpoint's positional order.
  if (!start.name_size() || !goal->name_size()) return true;
  auto ordered = GroupPositions(*goal, names);
  if (!ordered.position_size()) return false;
  goal->Swap(&ordered);
  return true;
}

}  // namespace automanip
