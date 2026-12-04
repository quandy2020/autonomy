/* Copyright 2026 The Openbot Authors. */
/** @file route_planner.hpp
 * @brief Serialized incremental visibility routing over immutable map read views.
 */
#pragma once
#include <functional>
#include <mutex>
#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <vector>
#include "autonomy/planning/planner/vista/graph_updater.hpp"
#include "autonomy/planning/planner/vista/dynamic_graph.hpp"
#include "autonomy/planning/planner/vista/terrain_planner.hpp"
#include "autonomy/planning/planner/vista/vista_constants.hpp"
#include "autonomy/common/navigation/reachability.hpp"

namespace autonomy::planning::planner::vista {
/** @brief Small immutable certificate copied from the graph owner under its lock.
 * @details Geometry revision is the graph's actual consumed version. Neither a
 * query nor wall-clock time creates observation or mapper-recovery evidence.
 */
struct VistaMapEvidence {
    std::uint64_t map_epoch = 0;  ///< Coordinate generation of the graph.
    std::uint64_t geometry_revision = 0;  ///< Geometry consumed by the graph.
    std::uint64_t watermark = 0;  ///< Diagnostic upstream watermark.
    perception::ObservationCut observation_cut{};  ///< Actual incorporated source prefixes.
    perception::ObservationCut observation_baseline{};  ///< Excluded recovered history.
    std::uint64_t observation_recovery_generation = 0;  ///< Upstream recovery identity.
    std::string frame_id;  ///< Explicit frame; never used to encode hidden metadata.
};
/** @brief Route result and its source geometry; execution safety is a separate authority. */
struct VistaRoute {
    autonomy::navigation::Path path;  ///< Complete world-frame route.
    double length = 0;  ///< Sum of route chord lengths, meters.
    std::uint64_t map_epoch = 0;  ///< Coordinate generation used by this result.
    std::uint64_t geometry_revision = 0;  ///< Consumed map geometry revision.
    bool success = false;  ///< A checked route connects start and goal.
    bool used_grid_fallback = false;  ///< Sparse graph required independent grid routing.
    bool canceled = false;  ///< Caller requested cancellation before completion.
    bool execution_verified = false;  ///< Never asserted by this planar route planner.
    std::optional<VistaMapEvidence> evidence;  ///< Certificate from the same snapshot as this route.
    bool attempted = false;  ///< Goal unreachable; path is the closest reachable approach.
    double attempted_distance = 0;  ///< Remaining distance from the attempted end to the goal.
    bool goal_adjusted = false;  ///< Goal moved out of an obstacle/unknown pocket into free space.
    double goal_adjust_distance = 0;  ///< Distance from the requested goal to the adjusted goal.
    Pose2d goal_pose;  ///< Actual route terminus, equal to the request unless goal_adjusted.
    bool used_momentum = false;  ///< Route reused a previous verified path after a small move.
};
/** @brief One route-planner configuration; every default is a named constant. */
struct VistaRoutePlannerOptions {
    autonomy::navigation::SafetyOptions safety;  ///< Robot geometry and floor limits.
    std::size_t maximum_nodes = kDefaultMaximumNodes;  ///< Persistent vertex budget.
    unsigned edge_confirmation_votes = kDefaultConfirmationVotes;  ///< Valid observations required.
    double goal_adjust_radius = kDefaultGoalAdjustRadius;  ///< Free-space reprojection radius, metres.
    double momentum_distance = kDefaultMomentumDistance;  ///< Momentum reuse distance, metres.
    unsigned momentum_threshold = kDefaultMomentumThreshold;  ///< Maximum momentum reuses.
    DynamicGraphOptions dynamic;  ///< Vote, locality and corridor policy.
    TerrainPlannerOptions terrain;  ///< Measured terrain corridor settings.
    std::size_t maximum_connections = kDefaultMaximumConnections;  ///< Fanout per new vertex.
    SurfaceOptions surface;  ///< FAR contour tangent and convexity geometry.
    bool topology_filter = false;  ///< FAR TopoFilterContours; needs boundary-node semantics.
    bool use_image_contours = false;  ///< Use the pixel-domain FAR contour detector.
};
/** @brief Own one persistent graph and prevent routes from observing partial updates. */
class VistaRoutePlanner {
public:
    /** @brief Install one validated option set. */
    explicit VistaRoutePlanner(VistaRoutePlannerOptions options = {});
    /** @brief Compatibility constructor forwarding to VistaRoutePlannerOptions. */
    VistaRoutePlanner(autonomy::navigation::SafetyOptions safety,
                      std::size_t maximum_nodes = kDefaultMaximumNodes,
                      unsigned edge_confirmation_votes = kDefaultConfirmationVotes,
                      double goal_adjust_radius = kDefaultGoalAdjustRadius,
                      double momentum_distance = kDefaultMomentumDistance,
                      unsigned momentum_threshold = kDefaultMomentumThreshold,
                      DynamicGraphOptions dynamic = {},
                      TerrainPlannerOptions terrain = {});
    /** @brief Apply consecutive deltas, or fully refresh after a missing revision.
     * @throws std::invalid_argument The view violates geometry or epoch contracts.
     * @details Malformed views preserve accepted state. An exception during graph
     * mutation clears the graph and suspends routing until a successful refresh.
     */
    GraphUpdateStats Update(const perception::MapReadView& map);
    /** @brief Apply a view and centre local terrain evidence on the robot. */
    GraphUpdateStats Update(const perception::MapReadView& map, const Pose2d& robot);
    /** @brief Find a checked route with cancelable graph search and grid fallback. */
    VistaRoute CreateRoute(const Pose2d& start, const Pose2d& goal,
                            const std::function<bool()>& canceled = {}) const;
    /** @brief Let the route model cross unmapped cells.
     * @details Exploration must be able to plan toward frontier candidates that
     * lie beyond the mapped area; execution safety stays with the command gate.
     */
    void SetAllowUnknown(bool allow);
    /** @brief Return an owned graph copy serialized against updates. */
    VisibilityGraph GraphSnapshot() const;
    /** @brief Read provenance without copying graph vertices and edges.
     * @return No evidence when an update failed or no map has been admitted.
     */
    std::optional<VistaMapEvidence> Evidence() const;
    /** @brief Dynamic-graph policy and its latest near/wide decisions. */
    const DynamicGraph& dynamic_graph() const { return dynamic_; }
private:
    /** @brief FAR goal-edge vote window, keyed by goal cell and vertex. */
    struct GoalVoteWindow {
        std::array<std::uint8_t, 32> votes{};  ///< 1 admitted, 0 blocked.
        unsigned char count = 0;  ///< Occupied slots.
        unsigned char head = 0;  ///< Next slot.
        unsigned sum = 0;  ///< Admitted votes.
    };
    /** @brief Quantized goal identity used by the vote cache. */
    using GoalKey = std::pair<long long, long long>;
    /** @brief Push one goal observation and return the strict 2/3 decision. */
    bool VoteGoalConnection(const GoalKey& key, NodeId node, bool admitted) const;
    /** @brief Shared update body; topology_robot is absent for map-only views. */
    GraphUpdateStats UpdateMap(const perception::MapReadView& map, const Pose2d& center,
                               const std::optional<Pose2d>& topology_robot);
    mutable std::mutex mutex_;  ///< Protect accepted map, graph and updater state.
    VistaRoutePlannerOptions options_;  ///< Configured limits and policies.
    mutable DynamicGraph dynamic_;  ///< Vote windows, locality sets and traversed links.
    TerrainPlanner terrain_;  ///< Measured terrain evidence for the current view.
    GraphUpdater updater_;  ///< Persistent contour and edge spatial update owner.
    VisibilityGraph graph_;  ///< Current graph, inaccessible for routing during mutations.
    std::optional<perception::MapReadView> map_;  ///< Last accepted view and epoch contract.
    bool ready_ = false;  ///< False after an update failure; old geometry cannot authorize routing.
    mutable std::mutex goal_votes_mutex_;  ///< Protect the goal vote cache.
    mutable std::map<GoalKey, std::map<NodeId, GoalVoteWindow>> goal_votes_;  ///< FAR goal vote queues.
    mutable std::mutex momentum_mutex_;  ///< Protect the last verified path and its counters.
    mutable std::vector<Pose2d> recorded_path_;  ///< Last verified route from its admitted start to goal.
    mutable Pose2d last_goal_;  ///< Goal of the recorded route.
    mutable Pose2d last_start_;  ///< Start of the recorded route.
    mutable unsigned momentum_counter_ = 0;  ///< Consecutive momentum reuses.
};
}  // namespace autonomy::planning::planner::vista
