/*
 * Copyright 2026 The Openbot Authors
 */

/**
 * @file pose_interpolation.hpp
 * @brief geometry_msgs::Pose helpers (shared by cartesian / pilz).
 */

#pragma once

#include <Eigen/Geometry>
#include <cmath>

#include <automsgs/msgs/geometry_msgs/pose.pb.h>

namespace automanip {
namespace kinematics {

/**
 * @brief Interpolate translation linearly and orientation at constant angular
 * speed.
 * @param[in] a Start pose.
 * @param[in] b End pose.
 * @param[in] t Factor in [0, 1].
 * @return Interpolated pose (normalized orientation).
 */
inline automsgs::msgs::geometry_msgs::Pose InterpolatePose(
    const automsgs::msgs::geometry_msgs::Pose& a,
    const automsgs::msgs::geometry_msgs::Pose& b, double t) {
  automsgs::msgs::geometry_msgs::Pose out;
  const double u = 1.0 - t;
  out.mutable_position()->set_x(u * a.position().x() + t * b.position().x());
  out.mutable_position()->set_y(u * a.position().y() + t * b.position().y());
  out.mutable_position()->set_z(u * a.position().z() + t * b.position().z());
  const auto rotation = [](const auto& pose) {
    const auto& q = pose.orientation();
    return Eigen::Quaterniond(q.w(), q.x(), q.y(), q.z());
  };
  const auto start = rotation(a);
  const auto end = rotation(b);
  // Preserve an invalid quaternion for downstream pose validation.
  if (!std::isfinite(start.norm()) || !std::isfinite(end.norm()) ||
      start.norm() <= 1e-12 || end.norm() <= 1e-12)
    return out;
  const auto q = start.normalized().slerp(t, end.normalized()).normalized();
  auto* orientation = out.mutable_orientation();
  orientation->set_w(q.w());
  orientation->set_x(q.x());
  orientation->set_y(q.y());
  orientation->set_z(q.z());
  return out;
}

}  // namespace kinematics
}  // namespace automanip
