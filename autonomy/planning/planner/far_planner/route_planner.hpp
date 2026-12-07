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
 * @class autonomy::planning::planner::far_planner::FarRoutePlanner
 * @file route_planner.hpp
 * @brief Serialized incremental visibility routing over immutable map read views.
 */
#pragma once
#include <functional>
#include <memory>
#include <mutex>
#include <cstdint>
#include <optional>
#include <vector>
#include "autonomy/planning/planner/far_planner/graph_updater.hpp"
#include "autonomy/planning/planner/far_planner/dynamic_graph.hpp"
#include "autonomy/planning/planner/far_planner/terrain_planner.hpp"
#include "autonomy/planning/planner/far_planner/scan_handler.hpp"
#include "autonomy/planning/planner/far_planner/far_planner_constants.hpp"
#include "autonomy/common/navigation/reachability.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
class GraphPlanner;
/** @brief Small immutable certificate copied from the graph owner under its lock.
 * @details Geometry revision is the graph's actual consumed version. Neither a
 * query nor wall-clock time creates observation or mapper-recovery evidence.
 */
struct FarMapEvidence {
    // Coordinate generation of the graph.
    std::uint64_t map_epoch = 0;

    // Geometry consumed by the graph.
    std::uint64_t geometry_revision = 0;

    // Diagnostic upstream watermark.
    std::uint64_t watermark = 0;

    // Actual incorporated source prefixes.
    perception::ObservationCut observation_cut{};

    // Excluded recovered history.
    perception::ObservationCut observation_baseline{};

    // Upstream recovery identity.
    std::uint64_t observation_recovery_generation = 0;

    // Explicit frame; never used to encode hidden metadata.
    std::string frame_id;

    // In-process, includes transient scan updates.
    std::uint64_t observation_revision = 0;
};

/**
 * @brief Build the provenance certificate from one graph snapshot.
 * @param[in] graph Accepted graph carrying the observation prefix.
 * @param[in] frame Explicit map frame.
 * @return Evidence owned by the caller and valid only with that graph snapshot.
 */
inline FarMapEvidence MakeMapEvidence(const VisibilityGraph& graph,
                                      const std::string& frame) {
    return {graph.map_epoch, graph.geometry_revision, graph.observation_watermark,
            graph.observation_cut, graph.observation_baseline,
            graph.observation_recovery_generation, frame,
            graph.observation_revision};
}
/**
 * @brief Route result and its source geometry; execution safety is a separate authority.
 */
struct FarRoute {
    // Complete world-frame route.
    autonomy::navigation::Path path;

    // Sum of route chord lengths, meters.
    double length = 0;

    // Coordinate generation used by this result.
    std::uint64_t map_epoch = 0;

    // Consumed map geometry revision.
    std::uint64_t geometry_revision = 0;

    // A checked route connects start and goal.
    bool success = false;

    // Sparse graph required independent grid routing.
    bool used_grid_fallback = false;

    // Caller requested cancellation before completion.
    bool canceled = false;

    // Never asserted by this planar route planner.
    bool execution_verified = false;

    // Certificate from the same snapshot as this route.
    std::optional<FarMapEvidence> evidence;

    // Goal unreachable; path is the closest reachable approach.
    bool attempted = false;

    // Remaining distance from the attempted end to the goal.
    double attempted_distance = 0;

    // Goal moved out of an obstacle/unknown pocket into free space.
    bool goal_adjusted = false;

    // Distance from the requested goal to the adjusted goal.
    double goal_adjust_distance = 0;

    // Actual route terminus, equal to the request unless goal_adjusted.
    Pose2d goal_pose;

    // Route reused a previous verified path after a small move.
    bool used_momentum = false;
};
/**
 * @brief One route-planner configuration; every default is a named constant.
 */
struct FarRoutePlannerOptions {
    // Robot geometry and floor limits.
    autonomy::navigation::SafetyOptions safety;

    // Persistent vertex budget.
    std::size_t maximum_nodes = kDefaultMaximumNodes;

    // Valid observations required.
    unsigned edge_confirmation_votes = kDefaultConfirmationVotes;

    // Free-space reprojection radius, metres.
    double goal_adjust_radius = kDefaultGoalAdjustRadius;

    // Momentum reuse distance, metres.
    double momentum_distance = kDefaultMomentumDistance;

    // Maximum momentum reuses.
    unsigned momentum_threshold = kDefaultMomentumThreshold;

    // Vote, locality and corridor policy.
    DynamicGraphOptions dynamic;

    // Measured terrain corridor settings.
    TerrainPlannerOptions terrain;

    // Fanout per new vertex.
    std::size_t maximum_connections = kDefaultMaximumConnections;

    // FAR contour tangent and convexity geometry.
    SurfaceOptions surface;

    // FAR TopoFilterContours; needs boundary-node semantics.
    bool topology_filter = false;

    // Follow FAR GraphPlanner coverage filtering in the search adjacency.
    bool require_covered_nodes = true;

    // Use the pixel-domain FAR contour detector.
    bool use_image_contours = false;

    // 3D lidar / RGB-D voxel occupancy.
    ScanHandlerOptions scan;
};
/**
 * @brief Lightweight, lock-protected planner counters for runtime diagnostics.
 * @details Durations are wall-clock milliseconds around successful graph
 *          updates and completed route queries. They are not execution-safety
 *          evidence and do not imply a control deadline was met.
 */
struct FarPlannerMetrics {
    // Successful graph updates.
    std::uint64_t updates = 0;

    // Completed route queries, successful or not.
    std::uint64_t queries = 0;

    // Latest and cumulative update duration, milliseconds.
    double last_update_ms = 0.0;
    double total_update_ms = 0.0;

    // Latest and cumulative query duration, milliseconds.
    double last_query_ms = 0.0;
    double total_query_ms = 0.0;

    // Published graph scale.
    std::size_t nodes = 0;
    std::size_t edges = 0;
    std::size_t covered_nodes = 0;
};
/**
 * @brief Own one persistent graph and prevent routes from observing partial updates.
 */
class FarRoutePlanner {
public:
    /**
     * @brief Construct the owner of a persistent FAR graph.
     * @param[in] options Route geometry, capacity, sensor and graph policies.
     * @throws std::invalid_argument If a geometry, capacity or sensor option is invalid.
     */
    explicit FarRoutePlanner(FarRoutePlannerOptions options = {});
    /**
     * @brief Construct the route planner from the individual compatibility settings.
     * @param[in] safety Footprint and terrain limits.
     * @param[in] maximum_nodes Persistent graph node budget.
     * @param[in] edge_confirmation_votes Required confirmations in the non-dynamic edge admission branch.
     * @param[in] goal_adjust_radius Maximum goal displacement, in metres.
     * @param[in] momentum_distance Maximum start displacement for route reuse, in metres.
     * @param[in] momentum_threshold Maximum consecutive reuses of the cached route.
     * @param[in] dynamic Edge votes and graph locality policy.
     * @param[in] terrain Local terrain corridor policy.
     */
    FarRoutePlanner(autonomy::navigation::SafetyOptions safety,
                      std::size_t maximum_nodes = kDefaultMaximumNodes,
                      unsigned edge_confirmation_votes = kDefaultConfirmationVotes,
                      double goal_adjust_radius = kDefaultGoalAdjustRadius,
                      double momentum_distance = kDefaultMomentumDistance,
                      unsigned momentum_threshold = kDefaultMomentumThreshold,
                      DynamicGraphOptions dynamic = {},
                      TerrainPlannerOptions terrain = {});
    FarRoutePlanner(const FarRoutePlanner&) = delete;
    FarRoutePlanner& operator=(const FarRoutePlanner&) = delete;
    ~FarRoutePlanner();
    /**
     * @brief Apply a map without a new robot pose.
     * @param[in] map Immutable, versioned view of the planner map.
     * @return Graph mutation statistics. An older map is ignored.
     * @throws std::invalid_argument If the view violates the map contract.
     */
    GraphUpdateStats Update(const perception::MapReadView& map);
    /**
     * @brief Apply a map with the robot pose for local terrain and scan updates.
     * @param[in] map Immutable, versioned view of the planner map.
     * @param[in] robot Finite robot pose in the map frame.
     * @return Graph mutation statistics. An older map is ignored.
     * @throws std::invalid_argument If the view or robot pose is invalid.
     */
    GraphUpdateStats Update(const perception::MapReadView& map, const Pose2d& robot);
    /**
     * @brief Search the accepted graph snapshot, with grid fallback when enabled.
     * @param[in] start Requested start pose in the map frame.
     * @param[in] goal Requested goal pose in the map frame.
     * @param[in] canceled Optional predicate that requests early termination.
     * @return A route with snapshot evidence, or an unsuccessful or canceled result.
     */
    FarRoute CreateRoute(const Pose2d& start, const Pose2d& goal,
                            const std::function<bool()>& canceled = {}) const;
    /**
     * @brief Set the unknown-cell policy for the normal lattice route model.
     * @param[in] allow True to allow unmapped cells. The next update refreshes the graph.
     */
    void SetAllowUnknown(bool allow);
    /**
     * @brief Copy the current graph under the owner lock.
     * @return An owned copy of the current graph.
     */
    VisibilityGraph GraphSnapshot() const;
    /**
     * @brief Borrow the published immutable graph.
     * @return Shared graph snapshot, or null before a successful update or after invalidation.
     */
    std::shared_ptr<const VisibilityGraph> SharedGraph() const;
    /**
     * @brief Copy the accepted map and observation provenance.
     * @return Snapshot evidence, or std::nullopt when no usable graph is published.
     */
    std::optional<FarMapEvidence> Evidence() const;
    /**
     * @brief Copy runtime update/query counters and published graph scale.
     * @return Counters under the graph-owner lock.
     */
    FarPlannerMetrics Metrics() const;
    /**
     * @brief Store independently measured traversal for corridor tagging.
     * @param[in] map_epoch Alignment epoch in which the poses were measured.
     * @param[in] path Ordered execution poses in the map frame. Empty clears the corridor.
     * @return True if the epoch matches the accepted graph and all poses are finite.
     */
    bool RecordTraversal(std::uint64_t map_epoch, const std::vector<Pose2d>& path);
    /**
     * @brief Dynamic-graph policy and its latest near/wide decisions.
     */
    const DynamicGraph& dynamic_graph() const { return dynamic_; }
    /**
     * @brief Create readers for the configured PointCloud2 channels.
     * @param[in] node Autolink node used to create readers. May be null for offline injection.
     * @return True on success or when no readers are needed. False if reader creation fails.
     */
    bool StartObservation(autolink::Node* node);
    /**
     * @return 3D lidar / RGB-D scan occupancy owner.
     */
    ScanHandler& scan_handler() { return scan_handler_; }
    const ScanHandler& scan_handler() const { return scan_handler_; }
private:
    /**
     * @brief Update the scan overlay, terrain, graph and geometry snapshot together.
     * @param[in] map Candidate source map view.
     * @param[in] center Fallback center in the map frame.
     * @param[in] topology_robot Measured robot pose when the caller supplies one.
     * @return Graph mutation statistics for the accepted update.
     */
    GraphUpdateStats UpdateMap(const perception::MapReadView& map, const Pose2d& center,
                               const std::optional<Pose2d>& topology_robot);
    /**
     * @brief Clone graph_ when a route snapshot still holds the published instance.
     */
    void EnsureWritableGraph();

    // Protect accepted map, graph and updater state.
    mutable std::mutex mutex_;

    // Configured limits and policies.
    FarRoutePlannerOptions options_;

    // Vote windows, locality sets and traversed links.
    DynamicGraph dynamic_;

    // Measured terrain evidence for the current view.
    TerrainPlanner terrain_;

    // FAR ScanHandler over 3D lidar / RGB-D clouds.
    ScanHandler scan_handler_;

    // Persistent contour and edge spatial update owner.
    GraphUpdater updater_;

    // FAR PathToGoal owner.
    std::unique_ptr<GraphPlanner> graph_planner_;

    // Copy-on-write published graph.
    std::shared_ptr<VisibilityGraph> graph_;

    // Geometry checker for the published view.
    std::shared_ptr<const EdgeValidator> validator_;

    // Last accepted view and epoch contract.
    std::optional<perception::MapReadView> map_;

    // Last robot pose in the accepted epoch.
    std::optional<Pose2d> scan_center_;

    // Unmodified source grid underlying the accepted scan overlay.
    std::shared_ptr<const autonomy::navigation::GridMap> source_grid_;

    // Latest scan sample revision consumed by the graph.
    std::uint64_t scan_sample_revision_ = 0;

    // Transient occupied cells in the accepted view.
    std::vector<std::size_t> scan_cells_;

    // False after an update failure; old geometry cannot authorize routing.
    bool ready_ = false;

    // Runtime observability; never part of route evidence.
    mutable FarPlannerMetrics metrics_;
};
}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
