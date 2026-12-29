/*
 * Copyright 2026 The Openbot Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @class autonomy::planning::planner::far_planner::FarPlanner
 * @file planner.hpp
 * @brief Native global planner backed by the original FAR visibility graph.
 * @details Global route success does not certify three-dimensional execution.
 */
#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PLANNER_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PLANNER_HPP_

#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include "autonomy/planning/common/planner_interface.hpp"
#include "autonomy/planning/planner/far_planner/options.hpp"
#include "autonomy/planning/planner/far_planner/perception/costmap_reader.hpp"
#include "autonomy/planning/planner/far_planner/route_planner.hpp"
#include "autonomy/planning/planner/far_planner/constants.hpp"

namespace autolink {
class Node;
}  // namespace autolink

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @brief GlobalPlanner implementation owning one shared route graph.
 * @details Public accessors are synchronized. External callbacks run outside the
 *          state mutex and stale requests cannot commit a path after reconfiguration. */
class FarPlanner final : public common::GlobalPlanner {
public:
    /**
     * @brief Provider returning an owned, immutable map view or no available map.
     */
    using MapViewSource = std::function<std::optional<perception::MapReadView>()>;

    /**
     * @brief Construct an unconfigured plugin for the native plugin manager.
     */
    FarPlanner() = default;

    /**
     * @brief Construct from the server's native configuration and shared Costmap.
     * @param[in] options Includes the FAR settings and native planner configuration.
     * @param[in] name Plugin instance id, for example far_planner.
     * @param[in] costmap Native owner supplying footprint and synchronized geometry.
     */
    FarPlanner(const proto::PlannerOptions& options, const std::string& name,
        std::shared_ptr<map::costmap_2d::Costmap2DWrapper> costmap);
    /**
     * @brief Construct with explicitly supplied settings, primarily for embedding.
     * @param[in] options Native planner options.
     * @param[in] name Plugin instance id.
     * @param[in] costmap Shared native Costmap; required and retained for its lifetime.
     * @param[in] settings Validated geometry and observation settings.
     */
    FarPlanner(const proto::PlannerOptions& options, const std::string& name,
        std::shared_ptr<map::costmap_2d::Costmap2DWrapper> costmap,
        PlannerSettings settings);

    /**
     * @brief Configure a factory-created plugin with a map consumer source.
     * @param[in] options Native options retained by the GlobalPlanner base.
     * @param[in] name Nonempty native instance id.
     * @param[in] source Sole immutable map-update source, shared with exploration.
     * @param[in] settings Geometry and observation settings for this instance.
     * @throws std::logic_error The plugin has already been configured.
     */
    void Configure(const proto::PlannerOptions& options, const std::string& name,
                   MapViewSource source, PlannerSettings settings = {});
    /**
     * @brief Replace the immutable map provider and invalidate in-flight requests.
     * @param[in] source Nonempty callback returning an accepted view or no available map.
     * @throws std::invalid_argument If the callback is empty.
     * @throws std::logic_error If the plugin has not been configured.
     */
    void SetMapViewSource(MapViewSource source);

    /**
     * @brief Replace the metadata attached to subsequent Costmap reads.
     * @param[in] metadata Upstream alignment and observation evidence.
     */
    void SetCostmapReadMetadata(CostmapReadMetadata metadata);

    /**
     * @brief Subscribe terrain, scan, local terrain, odometry, and command channels.
     * @param[in] node PlannerServer Autolink node; may be null (inject-only).
     * @return false when a configured channel fails CreateReader.
     */
    bool StartObservation(std::shared_ptr<autolink::Node> node);

    /** @brief Clear the shared FAR graph. Original `/reset_visibility_graph`. */
    void ResetGraph();
    /** @brief Pause or resume graph updates. Original `/update_visibility_graph`. */
    void SetStopUpdate(bool stop);
    /** @brief Switch attemptable / free-nav. Original `/planning_attemptable`. */
    void SetAttemptable(bool attemptable);
    /** @brief Merge a decoded visibility graph. Original `/decoded_vgraph`. */
    void ImportGraph(const automsgs::msgs::geometry_msgs::Graph& graph);

    /**
     * @return Shared graph owner used by both ordinary navigation and exploration.
     */
    std::shared_ptr<FarRoutePlanner> SharedRoutePlanner() const;

    /**
     * @return Last accepted owned map view, if a valid read has completed.
     */
    std::optional<perception::MapReadView> LatestMapView() const;

    /**
     * @return Last successful route and its version evidence, or no committed route.
     */
    std::optional<FarRoute> LastRoute() const;

    /**
     * @brief Query the configured graph without superseding a navigation action.
     * @param[in] start Exact source pose; occupied starts are never silently moved.
     * @param[in] goal Exact destination and final orientation.
     * @param[out] route Owned result with evidence from its actual graph snapshot.
     * @param[in] evidence_only Refresh the source and return provenance, with no path.
     * @param[in] cancel_checker Optional bounded-work predicate, called outside locks.
     * @return Native PlannerResultCode; evidence-only success does not set route.success.
     * @details Reconfiguration or concurrent geometry replacement rejects a stale
     * result. A query never reads LastRoute from another request.
     */
    uint32 QueryRoute(const automsgs::msgs::geometry_msgs::PoseStamped& start,
        const automsgs::msgs::geometry_msgs::PoseStamped& goal, FarRoute& route,
        bool evidence_only = false, std::function<bool()> cancel_checker = {});

    /**
     * @brief Generate a native path without exposing stale or partial output.
     * @param[in] start Valid start pose in the map view's frame.
     * @param[in] goal Valid goal pose, preserving the requested final orientation.
     * @param[out] plan Cleared on failure, cancellation and callback exceptions.
     * @param[in] cancel_checker Optional cancellation predicate, invoked without state locks.
     * @return A native PlannerResultCode; success is a planar route certificate only.
     */
    uint32 CreatePlan(const automsgs::msgs::geometry_msgs::PoseStamped& start,
        const automsgs::msgs::geometry_msgs::PoseStamped& goal,
        automsgs::msgs::nav_msgs::Path& plan,
        std::function<bool()> cancel_checker) override;

private:
    /**
     * @brief Install a validated route planner and native map reader.
     * @param[in] settings Geometry and observation policies for this instance.
     * @details The caller must serialize configuration.
     */
    void Initialize(PlannerSettings settings);

    // Protects configuration and committed request evidence.
    mutable std::mutex mutex_;

    // Installed geometry and capacity constraints.
    PlannerSettings settings_;

    // Truthful upstream source/alignment evidence.
    CostmapReadMetadata metadata_;

    // Locked native read bridge.
    std::shared_ptr<CostmapReader> costmap_reader_;

    // Sole persistent route graph owner.
    std::shared_ptr<FarRoutePlanner> route_planner_;

    // Optional externally owned immutable view source.
    MapViewSource map_source_;

    // Last version-checked read.
    std::optional<perception::MapReadView> latest_map_;

    // Last version-checked successful route.
    std::optional<FarRoute> last_route_;

    // Incremented whenever input configuration changes.
    std::uint64_t configuration_version_ = 0;

    // Latest request allowed to publish a path.
    std::uint64_t latest_request_ = 0;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PLANNER_HPP_
