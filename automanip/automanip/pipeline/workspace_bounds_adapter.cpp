/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/pipeline/workspace_bounds_adapter.hpp"

#include <cmath>
#include <limits>

#include "autolink/plugin_manager/plugin_manager.hpp"
#include "autonomy/common/logging.hpp"
#include "automanip/model/error_codes.hpp"
#include "automanip/pipeline/start_state_utils.hpp"

namespace automanip {
namespace planner {
namespace {

bool FiniteCorner(const automsgs::msgs::geometry_msgs::Vector3& p) {
  return std::isfinite(p.x()) && std::isfinite(p.y()) && std::isfinite(p.z());
}

}  // namespace

bool FixWorkspaceBoundsAdapter::Adapt(
    MotionPlanRequest* request,
    ::automanip::proto::MotionPlanResponse* /*response*/) const {
  if (!request) return true;
  auto* workspace = request->pb.mutable_workspace_parameters();
  const auto& min_c = workspace->min_corner();
  const auto& max_c = workspace->max_corner();
  const bool usable = FiniteCorner(min_c) && FiniteCorner(max_c);
  const double dx = max_c.x() - min_c.x();
  const double dy = max_c.y() - min_c.y();
  const double dz = max_c.z() - min_c.z();
  const double volume = usable ? dx * dy * dz : 0.0;
  if (usable && volume > std::numeric_limits<double>::epsilon()) return true;

  double bound = request->default_workspace_bound;
  if (!std::isfinite(bound) || bound <= 0.0) bound = 10.0;
  AINFO << "FixWorkspaceBounds: empty or degenerate workspace; using ±" << bound
        << " m cube";
  workspace->mutable_min_corner()->set_x(-bound);
  workspace->mutable_min_corner()->set_y(-bound);
  workspace->mutable_min_corner()->set_z(-bound);
  workspace->mutable_max_corner()->set_x(bound);
  workspace->mutable_max_corner()->set_y(bound);
  workspace->mutable_max_corner()->set_z(bound);
  return true;
}

AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN(FixWorkspaceBoundsAdapter,
                                        PlanningRequestAdapter);

bool CheckWorkspaceBoundsAdapter::Adapt(
    MotionPlanRequest* request,
    ::automanip::proto::MotionPlanResponse* response) const {
  if (!request) return true;
  const auto& workspace = request->pb.workspace_parameters();
  const auto& min_c = workspace.min_corner();
  const auto& max_c = workspace.max_corner();
  const bool usable = FiniteCorner(min_c) && FiniteCorner(max_c);
  const double volume =
      usable ? (max_c.x() - min_c.x()) * (max_c.y() - min_c.y()) *
                   (max_c.z() - min_c.z())
             : 0.0;
  if (usable && volume > std::numeric_limits<double>::epsilon()) return true;
  return FailPre(response, ErrorCode::INVALID_GOAL_CONSTRAINTS,
                 "Workspace bounds are empty or degenerate");
}

AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN(CheckWorkspaceBoundsAdapter,
                                        PlanningRequestAdapter);

}  // namespace planner
}  // namespace automanip
