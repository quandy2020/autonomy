// Copyright 2026 The Openbot Authors.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
/**
 * @file tare_planner.hpp
 * @brief TARE-compatible planner id backed by the sole native FAR graph.
 */
#pragma once

#include <automsgs/msgs/geometry_msgs/pose_stamped.pb.h>
#include <automsgs/msgs/nav_msgs/path.pb.h>

#include <functional>
#include <memory>
#include <optional>
#include <string>

#include "autonomy/planning/common/planner_interface.hpp"
#include "autonomy/planning/planner/far_planner/far_planner.hpp"
#include "autonomy/planning/proto/planning_options.pb.h"

namespace autonomy {
namespace map {
namespace costmap_2d {
class Costmap2DWrapper;
}  // namespace costmap_2d
}  // namespace map
}  // namespace autonomy

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Compatibility planner id delegating every point-to-point route to
 * FAR.
 * @details Asynchronous exploration is owned by autonomy/task/exploration. This
 * class owns no frontier lifecycle, traversal graph, or route search.
 */
class TarePlanner final : public common::GlobalPlanner
{
public:
    /**
     * @brief Construct an unconfigured plugin instance for the registry.
     */
    TarePlanner() = default;

    /**
     * @brief Constructs a standalone compatibility id with one FAR owner.
     * @param[in] options Planning server configuration.
     * @param[in] name Plugin instance name.
     * @param[in] costmap Shared autonomy costmap wrapper.
     * @details PlannerServer uses the shared-owner constructor below when both
     * FAR and TARE ids are installed.
     */
    TarePlanner(
        const proto::PlannerOptions& options, const std::string& name,
        std::shared_ptr<map::costmap_2d::Costmap2DWrapper> costmap);

    /**
     * @brief Constructs a configured compatibility id over an existing FAR
     * owner.
     * @param[in] options Planning server configuration.
     * @param[in] name Plugin instance name.
     * @param[in] costmap Shared native Costmap owner.
     * @param[in] far_planner Sole route-graph and map-evidence owner.
     * @throws std::invalid_argument If far_planner is null or uses another Costmap.
     */
    TarePlanner(
        const proto::PlannerOptions& options, const std::string& name,
        std::shared_ptr<map::costmap_2d::Costmap2DWrapper> costmap,
        std::shared_ptr<far_planner::FarPlanner> far_planner);

    /**
     * @brief Read the route owner shared with the FAR planner ID.
     * @return Shared FAR owner, or null when the plugin is not configured.
     */
    std::shared_ptr<far_planner::FarPlanner> SharedFarPlanner() const;

    /**
     * @brief Delegate a start-to-goal request to the configured FAR planner.
     * @param[in] start Exact route start pose.
     * @param[in] goal Exact route goal pose.
     * @param[out] path Output route; cleared on failure or cancellation.
     * @param[in] cancel_checker Cooperative cancellation callback.
     * @return A PlannerResultCode encoded as uint32.
     */
    uint32 CreatePlan(const automsgs::msgs::geometry_msgs::PoseStamped& start,
                      const automsgs::msgs::geometry_msgs::PoseStamped& goal,
                      automsgs::msgs::nav_msgs::Path& path,
                      std::function<bool()> cancel_checker) override;

    /**
     * @brief Rejects the retired planner-side exploration lifecycle.
     * @param[in] robot Legacy robot pose; unused by this entry point.
     * @param[in] home Legacy return pose; unused by this entry point.
     * @param[out] path Always cleared.
     * @param[out] exploration_complete Set to false when the pointer is non-null.
     * @param[in] cancel_checker Legacy cancellation predicate; never called.
     * @return PLANNER_INVALID_PLUGIN.
     * @deprecated Use task::exploration::ExplorationSession.
     */
    [[deprecated("Use task::exploration::ExplorationSession")]] uint32
    CreateExplorationPlan(
        const automsgs::msgs::geometry_msgs::PoseStamped& robot,
        const std::optional<automsgs::msgs::geometry_msgs::PoseStamped>& home,
        automsgs::msgs::nav_msgs::Path& path, bool* exploration_complete,
        const std::function<bool()>& cancel_checker = {}) const;

private:
    // FAR delegate used for point-to-point requests and route evidence.
    std::shared_ptr<far_planner::FarPlanner> far_planner_;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
