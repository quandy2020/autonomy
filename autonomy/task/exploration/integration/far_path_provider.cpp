/* Copyright 2026 The Openbot Authors. */
/** @file far_path_provider.cpp
 * @brief Forward exploration queries to the shared Vista planner instance.
 */
#include "autonomy/task/exploration/integration/far_path_provider.hpp"
#include <stdexcept>
namespace autonomy::task::exploration {

using ::autonomy::planning::planner::tare_planner::Pose2d;
using ::autonomy::planning::planner::tare_planner::RouteMapEvidence;

std::optional<RouteMapEvidence> FarPathProvider::Evidence() const {
    return planner_->Evidence();
}
FarPathProvider::FarPathProvider(std::shared_ptr<planning::planner::far_planner::FarRoutePlanner> planner)
    :planner_(std::move(planner)){if(!planner_)throw std::invalid_argument("Vista provider needs shared planner instance");}
planning::planner::far_planner::FarRoute FarPathProvider::Route(const Pose2d& start,const Pose2d& goal) const {
    return planner_->CreateRoute(start,goal);
}
planning::planner::far_planner::FarRoute FarPathProvider::Route(const Pose2d& start,const Pose2d& goal,
    const std::function<bool()>& canceled) const {
    return planner_->CreateRoute(start,goal,canceled);
}
}  // namespace autonomy::task::exploration
