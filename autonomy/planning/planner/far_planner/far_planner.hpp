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
 * @file far_planner.hpp
 * @brief Native global planner backed by a shared incremental visibility graph.
 * @details Global route success does not certify three-dimensional execution.
 */
#pragma once

#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include "autonomy/planning/common/planner_interface.hpp"
#include "autonomy/planning/planner/far_planner/map_handler.hpp"
#include "autonomy/planning/planner/far_planner/route_planner.hpp"
#include "autonomy/planning/planner/far_planner/far_planner_constants.hpp"

namespace autolink {
class Node;
}  // namespace autolink

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @brief Geometry and capacity settings for one native FAR instance.
 */
struct FarPlannerSettings {
    // Platform clearance and floor limits, in metres.
    autonomy::navigation::SafetyOptions safety;

    // Maximum persistent visibility nodes.
    std::size_t maximum_nodes = kDefaultMaximumNodes;

    // Maximum cells in accumulated read history.
    std::size_t maximum_cells = 2000000;

    // Consecutive validations required.
    unsigned edge_confirmation_votes = kDefaultConfirmationVotes;

    // Consecutive blocked observations before removal.
    unsigned edge_deletion_votes = kDefaultDeletionVotes;

    // FAR terrain radius, metres; 0 disables.
    double terrain_corridor_radius = kDefaultTerrainRadius;

    // FAR near-set radius used by shortcuts.
    double dynamic_near_distance = kDefaultNearDistance;

    // FAR wide-set radius for diagnostics.
    double dynamic_wide_distance = kDefaultWideDistance;

    // Fanout per new vertex.
    std::size_t maximum_connections = kDefaultMaximumConnections;

    // FAR contour topology filter (experimental).
    bool topology_filter = false;

    // Pixel-domain FAR ContourDetector.
    bool use_image_contours = false;

    // Input already accounts for the robot footprint.
    bool costmap_footprint_inflated = false;

    // Free-space goal reprojection, metres.
    double goal_adjust_radius = kDefaultGoalAdjustRadius;

    // Momentum reuse distance, metres.
    double momentum_distance = kDefaultMomentumDistance;

    // Maximum momentum reuses.
    unsigned momentum_threshold = kDefaultMomentumThreshold;

    // 3D lidar PointCloud2 channel.
    std::string terrain_cloud_channel;

    // Current-scan PointCloud2 channel.
    std::string scan_cloud_channel;

    // RGB-D PointCloud2 channel.
    std::string rgbd_cloud_channel;

    // FAR sensor range, metres.
    double sensor_range = kDefaultWideDistance;

    // FAR scan voxel vertical half-span, metres.
    double ceil_height = 2.0;
};

/**
 * @brief Convert native Protobuf settings without losing explicit zero margins.
 * @param[in] options Optional scalar settings; omitted fields use documented defaults.
 * @return Validated settings; robot radius is subsequently derived from Costmap.
 * @throws std::invalid_argument Invalid clearance or zero capacity.
 * @throws std::length_error Capacity cannot be represented by this process.
 */
FarPlannerSettings ReadFarPlannerSettings(const proto::FarPlannerOptions& options);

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
     * @param[in] settings Validated geometry and capacity limits.
     */
    FarPlanner(const proto::PlannerOptions& options, const std::string& name,
        std::shared_ptr<map::costmap_2d::Costmap2DWrapper> costmap,
        FarPlannerSettings settings);

    /**
     * @brief Configure a factory-created plugin with a map consumer source.
     * @param[in] options Native options retained by the GlobalPlanner base.
     * @param[in] name Nonempty native instance id.
     * @param[in] source Sole immutable map-update source, shared with exploration.
     * @param[in] settings Geometry and capacity limits for this instance.
     * @throws std::logic_error The plugin has already been configured.
     */
    void Configure(const proto::PlannerOptions& options, const std::string& name,
                   MapViewSource source, FarPlannerSettings settings = {});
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
     * @brief Subscribe ScanHandler to autodriver 3D lidar / RGB-D PointCloud2.
     * @param[in] node Planner-server Autolink node; may be null (inject-only).
     * @return false when a configured channel fails CreateReader.
     */
    bool StartObservation(autolink::Node* node);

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
     * @param[in] settings Geometry, capacity and observation policies for this instance.
     * @details The caller must serialize configuration.
     */
    void Initialize(FarPlannerSettings settings);

    // Protects configuration and committed request evidence.
    mutable std::mutex mutex_;

    // Installed geometry and capacity constraints.
    FarPlannerSettings settings_;

    // Truthful upstream source/alignment evidence.
    CostmapReadMetadata metadata_;

    // Locked native read bridge.
    std::shared_ptr<MapHandler> costmap_reader_;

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
