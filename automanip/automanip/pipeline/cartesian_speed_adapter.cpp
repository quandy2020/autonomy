/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/pipeline/cartesian_speed_adapter.hpp"

#include <algorithm>
#include <cmath>
#include <string>

#include "autolink/plugin_manager/plugin_manager.hpp"
#include "automanip/common/kinematics_interface.hpp"
#include "automanip/model/error_codes.hpp"
#include "automanip/model/joint_state_utilities.hpp"

namespace automanip {
namespace planner {
namespace {

using Path = automsgs::msgs::trajectory_msgs::JointTrajectory;

automsgs::msgs::sensor_msgs::JointState PointState(const Path& path, int i) {
  automsgs::msgs::sensor_msgs::JointState state;
  *state.mutable_name() = path.joint_names();
  const auto& point = path.points(i);
  *state.mutable_position() = point.positions();
  return state;
}

bool TipPose(const MotionPlanRequest& request, const Path& path, int i,
             const std::string& link,
             automsgs::msgs::geometry_msgs::Pose* pose) {
  const auto state = PointState(path, i);
  if (request.link_tree && !link.empty() &&
      request.link_tree->GetLinkPose(state, link, pose)) {
    return true;
  }
  if (request.kinematics) return request.kinematics->GetPositionFK(state, pose);
  return false;
}

double TranslationalDistance(const automsgs::msgs::geometry_msgs::Pose& a,
                             const automsgs::msgs::geometry_msgs::Pose& b) {
  const double dx = a.position().x() - b.position().x();
  const double dy = a.position().y() - b.position().y();
  const double dz = a.position().z() - b.position().z();
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

std::string SpeedLink(const MotionPlanRequest& request) {
  if (!request.pb.cartesian_speed_limited_link().empty())
    return request.pb.cartesian_speed_limited_link();
  if (request.model && !request.pb.group().empty()) {
    const auto* group = request.model->GetJointModelGroup(request.pb.group());
    if (group && !group->tip_frame().empty()) return group->tip_frame();
  }
  return {};
}

double SpeedLimit(const MotionPlanRequest& request) {
  if (request.pb.max_cartesian_speed() > 0)
    return request.pb.max_cartesian_speed();
  if (request.pb.cartesian_limits().max_translational_velocity() > 0)
    return request.pb.cartesian_limits().max_translational_velocity();
  return 0.0;
}

void ScaleTimedPath(Path* path, double scale) {
  if (!path || scale <= 1.0) return;
  for (int i = 0; i < path->points_size(); ++i) {
    auto* point = path->mutable_points(i);
    SetDurationSeconds(GetTrajectoryPointTimeSeconds(*path, i) * scale,
                       point->mutable_time_from_start());
    for (int j = 0; j < point->velocities_size(); ++j)
      point->set_velocities(j, point->velocities(j) / scale);
    for (int j = 0; j < point->accelerations_size(); ++j)
      point->set_accelerations(j, point->accelerations(j) / (scale * scale));
  }
}

}  // namespace

bool LimitMaxCartesianLinkSpeedAdapter::Adapt(
    MotionPlanRequest* request,
    ::automanip::proto::MotionPlanResponse* response) const {
  if (!request || !response || !response->success()) return true;
  const double limit = SpeedLimit(*request);
  if (!(limit > 0.0) || !std::isfinite(limit)) return true;
  auto* path = response->mutable_trajectory();
  if (path->points_size() < 2) return true;
  const std::string link = SpeedLink(*request);
  double peak = 0.0;
  automsgs::msgs::geometry_msgs::Pose prev;
  if (!TipPose(*request, *path, 0, link, &prev)) return true;
  for (int i = 1; i < path->points_size(); ++i) {
    automsgs::msgs::geometry_msgs::Pose pose;
    if (!TipPose(*request, *path, i, link, &pose)) return true;
    const double dt = GetTrajectoryPointTimeSeconds(*path, i) -
                      GetTrajectoryPointTimeSeconds(*path, i - 1);
    const double ds = TranslationalDistance(prev, pose);
    if (ds > 1e-12 && dt <= 0) {
      response->set_success(false);
      response->set_error_code(ErrorCode::INVALID_MOTION_PLAN);
      response->set_error("Cartesian speed limit needs a strictly timed path");
      response->clear_trajectory();
      return false;
    }
    if (dt > 0) peak = std::max(peak, ds / dt);
    prev = pose;
  }
  if (peak > limit) ScaleTimedPath(path, peak / limit);
  return true;
}

AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN(LimitMaxCartesianLinkSpeedAdapter,
                                        PlanningRequestAdapter);

}  // namespace planner
}  // namespace automanip
