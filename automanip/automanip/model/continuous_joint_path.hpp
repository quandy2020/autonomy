// Copyright 2026 The Openbot Authors
#pragma once

#include <cmath>
#include <string>

#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/model/robot_model.hpp"

namespace automanip {
namespace model {

inline bool IsContinuousJoint(const RobotModel* model,
                              const std::string& name) {
  if (!model) return false;
  for (const auto& joint : model->Joints()) {
    if (joint.name() == name) return joint.type() == "continuous";
  }
  return false;
}

inline double NearestAngle(double reference, double target) {
  const double pi = std::acos(-1.0);
  const double delta = target - reference;
  return std::abs(delta) <= pi ? target
                               : reference + std::remainder(delta, 2 * pi);
}

/** @brief Align the goal with the start before sampling the joint-space path.
 */
inline bool PrepareJointGoal(
    const RobotModel* model,
    const automsgs::msgs::sensor_msgs::JointState& start,
    automsgs::msgs::sensor_msgs::JointState* goal) {
  if (!AlignGoalPositions(start, goal)) return false;
  const auto& names = start.name_size() ? start.name() : goal->name();
  for (int j = 0; j < names.size(); ++j) {
    if (!IsContinuousJoint(model, names.Get(j))) continue;
    const double angle = NearestAngle(start.position(j), goal->position(j));
    if (!std::isfinite(angle)) return false;
    goal->set_position(j, angle);
  }
  return true;
}

/** @brief Validate positions and unwrap each continuous axis in trajectory
 * order. */
inline bool UnwindPath(const RobotModel* model,
                       automsgs::msgs::trajectory_msgs::JointTrajectory* path) {
  if (!path || path->points_size() == 0) return false;
  const int n = path->points(0).positions_size();
  if (n == 0 || (path->joint_names_size() && path->joint_names_size() != n))
    return false;
  for (const auto& point : path->points()) {
    if (point.positions_size() != n) return false;
    for (double q : point.positions()) {
      if (!std::isfinite(q)) return false;
    }
  }
  for (int j = 0; j < path->joint_names_size(); ++j) {
    if (!IsContinuousJoint(model, path->joint_names(j))) continue;
    for (int i = 1; i < path->points_size(); ++i) {
      const double angle = NearestAngle(path->points(i - 1).positions(j),
                                        path->points(i).positions(j));
      if (!std::isfinite(angle)) return false;
      path->mutable_points(i)->set_positions(j, angle);
    }
  }
  return true;
}

}  // namespace model
}  // namespace automanip
