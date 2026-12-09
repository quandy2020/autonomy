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
 * @class autonomy::planning::planner::far_planner::GraphUpdater
 * @file graph_updater.hpp
 * @brief Persistent contour vertex and visibility edge maintenance.
 */
#pragma once
#include <cstddef>
#include <optional>
#include <set>
#include <vector>
#include "autonomy/planning/planner/far_planner/contour_polygon.hpp"
#include "autonomy/planning/planner/far_planner/contour_graph.hpp"
#include "autonomy/planning/planner/far_planner/dynamic_graph.hpp"
#include "autonomy/planning/planner/far_planner/obstacle_contour.hpp"
#include "autonomy/planning/planner/far_planner/spatial_index.hpp"
#include "autonomy/planning/planner/far_planner/terrain_planner.hpp"
#include "autonomy/planning/planner/far_planner/far_planner_constants.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
/**
 * @brief Capacity and admission limits of one incremental graph.
 */
struct GraphUpdaterOptions {
    // Retained vertex budget.
    std::size_t maximum_nodes = kDefaultMaximumNodes;

    // Chord limit, metres.
    double maximum_edge_length = kDefaultMaximumEdgeLength;

    // Valid observations required.
    unsigned confirmation_votes = kDefaultConfirmationVotes;

    // Identity margin of a moved vertex, metres.
    double merge_margin = kDefaultMergeMargin;

    // Fanout per new vertex; 0 disables.
    std::size_t maximum_connections = kDefaultMaximumConnections;

    // FAR contour tangent and convexity geometry.
    SurfaceOptions surface;

    // Apply FAR ReprojectEdge trimming.
    bool project_edge_endpoints = false;

    // Use the pixel-domain FAR contour detector.
    bool use_image_contours = false;

    // Pixel detector window radius, metres.
    double sensor_range = kDefaultWideDistance;
};
/**
 * @brief Update affected graph regions, preserving matching contour identities.
 */
class GraphUpdater {
public:
    /**
     * @brief Construct an updater with explicit graph and geometry limits.
     * @param[in] options Node, edge, contour and locality limits.
     * @throws std::invalid_argument If the configured graph limits are invalid.
     */
    explicit GraphUpdater(GraphUpdaterOptions options = {});
    /**
     * @brief Construct an updater with individual compatibility limits.
     * @param[in] maximum_nodes Persistent vertex budget.
     * @param[in] maximum_edge_length Maximum candidate chord length, in metres.
     * @param[in] confirmation_votes Required confirmations without a dynamic policy.
     * @param[in] merge_margin Distance limit for retaining node identity, in metres.
     */
    GraphUpdater(std::size_t maximum_nodes, double maximum_edge_length,
                 unsigned confirmation_votes = kDefaultConfirmationVotes,
                 double merge_margin = kDefaultMergeMargin);
    /**
     * @brief Apply an immutable map delta to the retained visibility graph.
     * @param[in] map Versioned geometry and observation evidence, including any scan overlay.
     * @param[in] validator Geometry checker for the supplied view.
     * @param[in,out] graph Persistent visibility graph to update and stamp with accepted evidence.
     * @param[in] full_refresh True to recheck the previous and current map extents.
     * @param[in] robot Optional robot pose for local boundary and navigation-point updates.
     * @param[in] scan_overlay_changed True when the temporary occupied cells differ.
     * @param[in] has_scan_overlay True while scan occupancy contributes to the current view.
     * @param[in] new_scan_sample True only when a fresh sample was accepted.
     * @return Counts of graph mutations and candidate limits for this update.
     * @details The owner serializes updates and discards partial state on exceptions.
     */
    GraphUpdateStats Update(const perception::MapReadView& map,
                            const EdgeValidator& validator, VisibilityGraph& graph,
                            bool full_refresh = false,
                            const std::optional<Pose2d>& robot = std::nullopt,
                            bool scan_overlay_changed = false,
                            bool has_scan_overlay = false,
                            bool new_scan_sample = false);
    /**
     * @brief Discard spatial state after a failed mutation, retaining monotonic node IDs.
     */
    void Clear();
    /**
     * @brief Attach the optional dynamic vote and locality policy.
     * @param[in] dynamic Borrowed policy. Null disables dynamic admission.
     */
    void SetDynamicGraph(DynamicGraph* dynamic) { dynamic_ = dynamic; }
    /**
     * @brief Attach the optional terrain constraint.
     * @param[in] terrain Borrowed terrain checker. Null keeps planar admission.
     */
    void SetTerrainPlanner(const TerrainPlanner* terrain) { terrain_ = terrain; }
    /**
     * @brief Set the candidate fanout per new vertex.
     * @param[in] maximum Number of nearest candidates to consider. Zero keeps all candidates.
     */
    void SetMaximumConnections(std::size_t maximum) { maximum_connections_ = maximum; }
    /**
     * @brief Replace the surface geometry used during the next update.
     * @param[in] surface Contour tangent, convexity and direction parameters.
     */
    void SetSurfaceOptions(const SurfaceOptions& surface) { surface_ = surface; }
private:
    /**
     * @brief One admitted snapshot and the derived work sets of this pass.
     */
    struct UpdateContext {
        // Borrowed immutable snapshot.
        const perception::MapReadView& view;

        // Snapshot-bound geometry checks.
        const EdgeValidator& validator;

        // Graph mutated by this pass.
        VisibilityGraph& graph;

        // Halo-expanded dirty regions.
        std::vector<Bounds2d> regions;

        // Removed, merged or refreshed identities.
        std::set<NodeId> affected_nodes;

        // Identities created by this pass.
        std::set<NodeId> created_nodes;

        // Identities re-observed by this pass.
        std::set<NodeId> observed_nodes;

        // Bounds of the accepted view.
        Bounds2d extent;

        // Current graph uses transient scan occupancy.
        bool has_scan_overlay = false;

        // Advance an existing vote window once per update.
        bool new_observation = false;

        // Every retained edge must be reconsidered.
        bool full_refresh = false;
    };

    /**
     * @brief Compare a candidate map with the accepted graph version.
     * @param[in] view Candidate map snapshot.
     * @param[in] graph Last accepted graph.
     * @return True for older epochs or older geometry revisions in the same epoch.
     */
    bool IsStale(const perception::MapReadView& view,
                 const VisibilityGraph& graph) const;
    /**
     * @brief Publish upstream observation metadata without changing graph geometry.
     * @param[in] view Accepted map snapshot.
     * @param[in,out] graph Graph receiving the actual observation prefix and recovery metadata.
     */
    void PublishObservation(const perception::MapReadView& view, VisibilityGraph* graph) const;
    /**
     * @brief Select retained edges awaiting further valid observations.
     * @param[in] graph Current graph snapshot.
     * @return IDs of non-admitted edges that already have positive confirmation evidence.
     */
    static std::vector<EdgeId> PendingConfirmations(const VisibilityGraph& graph);
    /**
     * @brief Prepare the affected regions and work sets for a graph update.
     * @param[in] view Accepted geometry and dirty rectangles.
     * @param[in] validator Checker for the accepted view.
     * @param[in,out] graph Persistent graph to be updated.
     * @param[in] full_refresh Whether to revisit all geometry.
     * @param[in] reset Whether the map epoch has changed.
     * @param[in,out] stats Counters receiving the refresh classification.
     * @return A context borrowing the current view and graph.
     */
    UpdateContext MakeContext(const perception::MapReadView& view,
                              const EdgeValidator& validator, VisibilityGraph& graph,
                              bool full_refresh, bool reset, GraphUpdateStats* stats);
    void ReplacePolygons(const UpdateContext& context, const ContourMap& contours);
    /**
     * @brief Reconcile candidate poses with retained graph vertices.
     * @param[in,out] context Current graph and update work sets.
     * @param[in] candidates Extracted contour and frontier candidates.
     * @param[in,out] stats Counters for vertex insertions, removals and capacity hits.
     */
    void ReconcileNodes(UpdateContext* context,
                        const std::vector<ContourVertex>& candidates,
                        GraphUpdateStats* stats);
    /**
     * @brief Age vertices that no longer sit on any retained contour chain.
     * @param[in,out] context Current update and graph.
     * @param[in] contours Ordered contours rebuilt from the accepted graph.
     * @param[in,out] stats Receives removals performed by clear votes.
     * @details This is the native `ReEvaluateCorner` pass. It runs on every
     *          observation, including a map revision without geometry changes,
     *          so a vanished contour cannot stay alive just because the source
     *          stopped publishing new cells.
     */
    void ReevaluateCorners(UpdateContext* context,
                           const std::vector<OrderedContour>& contours,
                           GraphUpdateStats* stats);
    /**
     * @brief Refresh FAR near/wide membership and sticky vertex activation.
     * @param[in,out] context Current update and graph.
     * @details FAR UpdateGlobalNearNodes recomputes the near and wide sets,
     *          while IsActivateNavNode keeps a vertex active after its first
     *          local observation. The graph owner stores both states so a
     *          moving robot never deactivates evidence it has already used.
     */
    void RefreshNodeStates(UpdateContext* context);
    std::vector<OrderedContour> AnnotateSurfaces(VisibilityGraph* graph) const;
    /**
     * @brief Find edges touched by the update or by changed endpoint identities.
     * @param[in,out] context Current update and graph. Edges with removed endpoints are erased.
     * @return IDs of retained edges that need revalidation.
     */
    std::set<EdgeId> CollectAffectedEdges(UpdateContext* context);
    /**
     * @brief Revalidate retained edges and preserve the voting history of stable identities.
     * @param[in,out] context Current map, graph and observation admission state.
     * @param[in] affected Retained edge IDs selected for validation.
     * @param[in] contours Ordered contour chains for the current graph.
     * @param[in,out] stats Accumulated edge mutation counters.
     */
    void RefreshAffectedEdges(UpdateContext* context, const std::set<EdgeId>& affected,
                              const std::vector<OrderedContour>& contours,
                              GraphUpdateStats* stats);
    void CreateEdges(UpdateContext* context,
                     const std::vector<OrderedContour>& contours,
                     GraphUpdateStats* stats);
    /**
     * @brief Reconsider near-set pairs, matching FAR's neighbourhood re-check.
     */
    void ReconnectNearbyNodes(UpdateContext* context,
                              const std::vector<OrderedContour>& contours,
                              GraphUpdateStats* stats);
    /**
     * @brief Link every consecutive vertex pair of each ordered contour.
     * @param[in,out] context Snapshot, graph and dirty regions being updated.
     * @param[in] contours Ordered chains rebuilt for this update.
     * @details FAR GraphManager::AddPolygonContour keeps one chain link between
     *          neighbours on an obstacle outline. Without that backbone a dense
     *          contour decomposes into single-vertex components because the
     *          surface wedge rejects chords that run along the wall.
     */
    void ConnectContourChains(UpdateContext* context,
                              const std::vector<OrderedContour>& contours);

    void EnforceTopTwoContourConnections(UpdateContext* context);
    /**
     * @brief Recheck pending edges that were outside the affected-edge pass.
     * @param[in,out] context Graph, validator and observation admission state.
     * @param[in] contours Current ordered contour chains.
     * @param[in] pending_before Pending edge IDs to revisit.
     * @param[in,out] stats Pending and reconnected edge counters.
     */
    void AgePendingVotes(UpdateContext* context,
                         const std::vector<OrderedContour>& contours,
                         const std::vector<EdgeId>& pending_before,
                         GraphUpdateStats* stats);
    /**
     * @brief FAR internav: insert a trajectory vertex when the robot has moved.
     */
    void InsertInternav(UpdateContext* context, const std::optional<Pose2d>& robot,
                        GraphUpdateStats* stats);
    /**
     * @brief Collect counts for retained and annotated edges.
     * @param[in] graph Graph after the update.
     * @param[in,out] stats Statistics receiving current edge category counts.
     */
    static void PublishStats(const VisibilityGraph& graph, GraphUpdateStats* stats);

    // Maximum retained contour vertices.
    std::size_t maximum_nodes_;

    // Maximum chord length, meters.
    double maximum_edge_length_;

    // Observations required for admission.
    unsigned confirmation_votes_ = kDefaultConfirmationVotes;

    // Position margin for retaining a node identity, meters.
    double merge_margin_ = kDefaultMergeMargin;

    // Monotone across graph resets.
    std::uint64_t observation_revision_ = 0;

    // Monotonic IDs excluding reserved search endpoints.
    NodeId next_id_ = 1;

    // Spatial membership of valid and blocked edges.
    EdgeSpatialIndex index_;

    // Prior bounds needed to remove vanished vertices.
    std::optional<Bounds2d> previous_extent_;

    // Optional vote and locality policy.
    DynamicGraph* dynamic_ = nullptr;

    // Optional measured terrain evidence.
    const TerrainPlanner* terrain_ = nullptr;

    // Fanout bound; 0 disables.
    std::size_t maximum_connections_ = kDefaultMaximumConnections;

    // FAR surface geometry constants.
    SurfaceOptions surface_;

    // FAR ReprojectEdge trimming is enabled.
    bool project_edge_endpoints_ = false;

    // Pixel-domain contour detector is enabled.
    bool use_image_contours_ = false;

    // Pixel detector window radius, metres.
    double sensor_range_;
};
}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
