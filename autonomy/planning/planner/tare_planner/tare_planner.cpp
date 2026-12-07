// Copyright 2026 The Openbot Authors.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.

/**
 * @file tare_planner.cpp
 * @brief Register the TARE planner and delegate route generation to FAR.
 */
#include "autonomy/planning/planner/tare_planner/tare_planner.hpp"

#include <cstdint>
#include <stdexcept>
#include <utility>

#include "autolink/plugin_manager/plugin_manager.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

TarePlanner::TarePlanner(
    const proto::PlannerOptions& options, const std::string& name,
    std::shared_ptr<map::costmap_2d::Costmap2DWrapper> costmap)
    : GlobalPlanner(options, name, costmap),
      far_planner_(std::make_shared<far_planner::FarPlanner>(options, name + ".far_planner",
                                                   std::move(costmap))) {}

TarePlanner::TarePlanner(
    const proto::PlannerOptions& options, const std::string& name,
    std::shared_ptr<map::costmap_2d::Costmap2DWrapper> costmap,
    std::shared_ptr<far_planner::FarPlanner> far_planner)
    : GlobalPlanner(options, name, std::move(costmap)),
      far_planner_(std::move(far_planner)) {
    if (!far_planner_) {
        throw std::invalid_argument(
            "TARE compatibility requires a FAR owner");
    }
    if (far_planner_->GetCostmapWrapper() != GetCostmapWrapper()) {
        throw std::invalid_argument(
            "TARE compatibility and FAR require the same Costmap owner");
    }
}

std::shared_ptr<far_planner::FarPlanner> TarePlanner::SharedFarPlanner()
    const {
    return far_planner_;
}

uint32 TarePlanner::CreatePlan(
    const automsgs::msgs::geometry_msgs::PoseStamped& start,
    const automsgs::msgs::geometry_msgs::PoseStamped& goal,
    automsgs::msgs::nav_msgs::Path& path,
    std::function<bool()> cancel_checker) {
    path.Clear();
    if (!far_planner_) {
        return static_cast<uint32>(
            proto::PlannerResultCode::PLANNER_NOT_INITIALIZED);
    }
    return far_planner_->CreatePlan(start, goal, path, std::move(cancel_checker));
}

uint32 TarePlanner::CreateExplorationPlan(
    const automsgs::msgs::geometry_msgs::PoseStamped& robot,
    const std::optional<automsgs::msgs::geometry_msgs::PoseStamped>& home,
    automsgs::msgs::nav_msgs::Path& path, bool* exploration_complete,
    const std::function<bool()>& cancel_checker) const {
    static_cast<void>(robot);
    static_cast<void>(home);
    static_cast<void>(cancel_checker);
    path.Clear();
    if (exploration_complete) {
        *exploration_complete = false;
    }
    return static_cast<uint32>(
        proto::PlannerResultCode::PLANNER_INVALID_PLUGIN);
}

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

using autonomy::planning::common::GlobalPlanner;
using autonomy::planning::planner::tare_planner::TarePlanner;
AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN(TarePlanner, GlobalPlanner);
