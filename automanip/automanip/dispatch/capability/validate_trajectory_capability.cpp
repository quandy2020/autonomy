/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/dispatch/capability/validate_trajectory_capability.hpp"

#include <algorithm>

#include "autolink/plugin_manager/plugin_manager.hpp"
#include "automanip/pipeline/trajectory_validation.hpp"
#include "automanip/constraints/constraint_samplers.hpp"
#include "automanip/manipulation_server.hpp"

namespace automanip {
namespace dispatch {

bool ValidateTrajectoryCapability::Init(ManipulationServer* server) {
  server_ = server;
  return server_ != nullptr;
}

ErrorCode ValidateTrajectoryCapability::Validate(
    const automsgs::msgs::trajectory_msgs::JointTrajectory& trajectory,
    const planner::MotionPlanRequest& constraints) const {
  if (!server_ || !server_->scene()) {
    return ErrorCode::INVALID_PLANNING_SCENE;
  }
  planner::MotionPlanRequest req = constraints;
  const auto limits = server_->ExecutionLimits();
  req.model = limits.model;
  req.pb.set_max_velocity(
      std::min(req.pb.max_velocity(), limits.pb.max_velocity()));
  req.pb.set_max_acceleration(
      std::min(req.pb.max_acceleration(), limits.pb.max_acceleration()));
  req.kinematics = server_->SharedKinematics();
  if (!::automanip::trajectory::ValidateTimedTrajectory(trajectory, &req) ||
      !constraints::SatisfiesPathConstraints(req, trajectory) ||
      !server_->scene()->IsPathValidDense(trajectory, 4)) {
    return ErrorCode::INVALID_MOTION_PLAN;
  }
  return ErrorCode::SUCCESS;
}

AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN(ValidateTrajectoryCapability,
                                        Capability);

}  // namespace dispatch
}  // namespace automanip
