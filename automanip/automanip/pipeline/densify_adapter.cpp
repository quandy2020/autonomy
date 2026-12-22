/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/pipeline/densify_adapter.hpp"

#include <algorithm>
#include <cmath>

#include "autolink/plugin_manager/plugin_manager.hpp"
#include "automanip/model/continuous_joint_path.hpp"
#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/pipeline/start_state_prefix.hpp"

namespace automanip {
namespace planner {

bool DensifyJointTrajectoryAdapter::Adapt(
    MotionPlanRequest* request,
    ::automanip::proto::MotionPlanResponse* response) const {
  if (!request || !response || !response->success() ||
      response->trajectory().points_size() < 2) {
    return true;
  }
  auto path = response->trajectory();
  const auto fail = [&] {
    response->set_success(false);
    response->set_error_code(proto::INVALID_MOTION_PLAN);
    response->set_error("Invalid joint path or densification budget exceeded");
    response->clear_trajectory();
    return false;
  };
  if (!std::isfinite(max_joint_step_) || max_joint_step_ <= 0 ||
      !model::UnwindPath(request->model.get(), &path))
    return fail();
  automsgs::msgs::trajectory_msgs::JointTrajectory dense;
  *dense.mutable_header() = path.header();
  *dense.mutable_joint_names() = path.joint_names();
  bool timed = true;
  // Keep the FixStartStateBounds / FixStartStateCollision prefix waypoints
  // untouched; only densify edges of the planned path after them.
  const int first = StartStatePrefixPointCount(*request, path);
  for (int i = 0; i < first; ++i) {
    *dense.add_points() = path.points(i);
  }
  if (first >= path.points_size()) {
    response->mutable_trajectory()->Swap(&dense);
    return true;
  }
  for (int i = first; i + 1 < path.points_size(); ++i) {
    const auto& a = path.points(i);
    const auto& b = path.points(i + 1);
    const double start = GetTrajectoryPointTimeSeconds(path, i);
    const double end = GetTrajectoryPointTimeSeconds(path, i + 1);
    if (end <= start) timed = false;
    *dense.add_points() = a;
    double max_dq = 0.0;
    for (int j = 0; j < a.positions_size(); ++j) {
      max_dq = std::max(max_dq, std::abs(b.positions(j) - a.positions(j)));
    }
    const double intervals = std::max(1.0, std::ceil(max_dq / max_joint_step_));
    if (!std::isfinite(intervals) ||
        intervals > 100000 - dense.points_size() + 1)
      return fail();
    for (int k = 1; k < static_cast<int>(intervals); ++k) {
      const double t = k / intervals;
      auto* point = dense.add_points();
      for (int j = 0; j < a.positions_size(); ++j)
        point->add_positions((1 - t) * a.positions(j) + t * b.positions(j));
      if (a.effort_size() == b.effort_size()) {
        for (int j = 0; j < a.effort_size(); ++j)
          point->add_effort((1 - t) * a.effort(j) + t * b.effort(j));
      }
      // No derivative is prescribed for a newly inserted geometric waypoint.
      if (timed)
        SetDurationSeconds(start + t * (end - start),
                           point->mutable_time_from_start());
    }
  }
  *dense.add_points() = path.points(path.points_size() - 1);
  if (!timed) {
    for (int i = 0; i < dense.points_size(); ++i) {
      SetDurationSeconds(0.05 * i,
                         dense.mutable_points(i)->mutable_time_from_start());
    }
  }
  response->mutable_trajectory()->Swap(&dense);
  return true;
}

AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN(DensifyJointTrajectoryAdapter,
                                        PlanningRequestAdapter);

}  // namespace planner
}  // namespace automanip
