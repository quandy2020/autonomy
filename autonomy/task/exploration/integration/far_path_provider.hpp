/* Copyright 2026 The Openbot Authors. */
#pragma once
#include "autonomy/planning/planner/tare_planner/routing/path_provider.hpp"
namespace autonomy::task::exploration {

using ::autonomy::planning::planner::tare_planner::PathProvider;
using ::autonomy::planning::planner::tare_planner::Pose2d;
using ::autonomy::planning::planner::tare_planner::RouteMapEvidence;

class FarPathProvider final : public PathProvider {
public:
    explicit FarPathProvider(std::shared_ptr<planning::planner::far_planner::FarRoutePlanner> planner);
    planning::planner::far_planner::FarRoute Route(const Pose2d& start,const Pose2d& goal) const override;
    planning::planner::far_planner::FarRoute Route(const Pose2d& start,const Pose2d& goal,
        const std::function<bool()>& canceled) const override;
    const std::shared_ptr<planning::planner::far_planner::FarRoutePlanner>& planner() const{return planner_;}
    std::optional<RouteMapEvidence> Evidence() const override;
private:
    std::shared_ptr<planning::planner::far_planner::FarRoutePlanner> planner_;
};
}  // namespace autonomy::task::exploration
