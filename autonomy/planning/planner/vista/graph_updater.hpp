/* Copyright 2026 The Openbot Authors. */
/** @file graph_updater.hpp
 * @brief Persistent contour vertex and visibility edge maintenance.
 */
#pragma once
#include <cstddef>
#include <optional>
#include <set>
#include <vector>
#include "autonomy/planning/planner/vista/contour_polygon.hpp"
#include "autonomy/planning/planner/vista/contour_ordering.hpp"
#include "autonomy/planning/planner/vista/dynamic_graph.hpp"
#include "autonomy/planning/planner/vista/obstacle_contour.hpp"
#include "autonomy/planning/planner/vista/spatial_index.hpp"
#include "autonomy/planning/planner/vista/terrain_planner.hpp"
#include "autonomy/planning/planner/vista/vista_constants.hpp"

namespace autonomy::planning::planner::vista {
/** @brief Capacity and admission limits of one incremental graph. */
struct GraphUpdaterOptions {
    std::size_t maximum_nodes = kDefaultMaximumNodes;  ///< Retained vertex budget.
    double maximum_edge_length = kDefaultMaximumEdgeLength;  ///< Chord limit, metres.
    unsigned confirmation_votes = kDefaultConfirmationVotes;  ///< Valid observations required.
    double merge_margin = kDefaultMergeMargin;  ///< Identity margin of a moved vertex, metres.
    std::size_t maximum_connections = kDefaultMaximumConnections;  ///< Fanout per new vertex; 0 disables.
    SurfaceOptions surface;  ///< FAR contour tangent and convexity geometry.
    bool project_edge_endpoints = false;  ///< Apply FAR ReprojectEdge trimming.
    bool use_image_contours = false;  ///< Use the pixel-domain FAR contour detector.
};
/** @brief Update affected graph regions, preserving matching contour identities. */
class GraphUpdater {
public:
    /** @brief Validate one explicit option set before any snapshot is admitted. */
    explicit GraphUpdater(GraphUpdaterOptions options = {});
    /** @brief Compatibility constructor that forwards to GraphUpdaterOptions. */
    GraphUpdater(std::size_t maximum_nodes, double maximum_edge_length,
                 unsigned confirmation_votes = kDefaultConfirmationVotes,
                 double merge_margin = kDefaultMergeMargin);
    /** @brief Apply a view; missing revisions or differences require a full refresh.
     * @param full_refresh Force all current and previous bounds to be reconsidered.
     * @details The owning planner serializes mutation and clears state on exceptions.
     */
    GraphUpdateStats Update(const perception::MapReadView& map,
                            const EdgeValidator& validator, VisibilityGraph& graph,
                            bool full_refresh = false,
                            const std::optional<Pose2d>& robot = std::nullopt);
    /** @brief Discard spatial state after a failed mutation, retaining monotonic node IDs. */
    void Clear();
    /** @brief Attach the dynamic-graph vote and locality policy; not owned. */
    void SetDynamicGraph(DynamicGraph* dynamic) { dynamic_ = dynamic; }
    /** @brief Attach measured terrain evidence; null keeps planar behaviour. */
    void SetTerrainPlanner(const TerrainPlanner* terrain) { terrain_ = terrain; }
    /** @brief Bound the fanout of one new vertex; zero keeps every pair. */
    void SetMaximumConnections(std::size_t maximum) { maximum_connections_ = maximum; }
    /** @brief Replace the FAR surface geometry used by the next update. */
    void SetSurfaceOptions(const SurfaceOptions& surface) { surface_ = surface; }
private:
    /** @brief One admitted snapshot and the derived work sets of this pass. */
    struct UpdateContext {
        const perception::MapReadView& view;  ///< Borrowed immutable snapshot.
        const EdgeValidator& validator;  ///< Snapshot-bound geometry checks.
        VisibilityGraph& graph;  ///< Graph mutated by this pass.
        std::vector<Bounds2d> regions;  ///< Halo-expanded dirty regions.
        std::set<NodeId> affected_nodes;  ///< Removed, merged or refreshed identities.
        std::set<NodeId> created_nodes;  ///< Identities created by this pass.
        std::set<NodeId> observed_nodes;  ///< Identities re-observed by this pass.
        Bounds2d extent;  ///< Bounds of the accepted view.
        bool full_refresh = false;  ///< Every retained edge must be reconsidered.
    };

    bool IsStale(const perception::MapReadView& view,
                 const VisibilityGraph& graph) const;
    bool VotesNeedAgeing(const VisibilityGraph& graph) const;
    void PublishObservation(const perception::MapReadView& view, VisibilityGraph* graph) const;
    static std::vector<EdgeId> PendingConfirmations(const VisibilityGraph& graph);
    UpdateContext MakeContext(const perception::MapReadView& view,
                              const EdgeValidator& validator, VisibilityGraph& graph,
                              bool full_refresh, bool reset, GraphUpdateStats* stats);
    void ReplacePolygons(const UpdateContext& context, const ContourMap& contours);
    void ReconcileNodes(UpdateContext* context,
                        const std::vector<ContourVertex>& candidates,
                        GraphUpdateStats* stats);
    std::vector<OrderedContour> AnnotateSurfaces(VisibilityGraph* graph) const;
    std::set<EdgeId> CollectAffectedEdges(UpdateContext* context);
    void RefreshAffectedEdges(UpdateContext* context, const std::set<EdgeId>& affected,
                              const std::vector<OrderedContour>& contours,
                              GraphUpdateStats* stats);
    void CreateEdges(UpdateContext* context,
                     const std::vector<OrderedContour>& contours,
                     GraphUpdateStats* stats);
    /** @brief Reconsider near-set pairs, matching FAR's neighbourhood re-check. */
    void ReconnectNearbyNodes(UpdateContext* context,
                              const std::vector<OrderedContour>& contours,
                              GraphUpdateStats* stats);
    void EnforceTopTwoContourConnections(UpdateContext* context);
    void AgePendingVotes(UpdateContext* context,
                         const std::vector<OrderedContour>& contours,
                         const std::vector<EdgeId>& pending_before,
                         GraphUpdateStats* stats);
    static void PublishStats(const VisibilityGraph& graph, GraphUpdateStats* stats);

    std::size_t maximum_nodes_;  ///< Maximum retained contour vertices.
    double maximum_edge_length_;  ///< Maximum chord length, meters.
    unsigned confirmation_votes_ = kDefaultConfirmationVotes;  ///< Observations required for admission.
    double merge_margin_ = kDefaultMergeMargin;  ///< Position margin for retaining a node identity, meters.
    NodeId next_id_ = 1;  ///< Monotonic IDs excluding reserved search endpoints.
    EdgeSpatialIndex index_;  ///< Spatial membership of valid and blocked edges.
    std::optional<Bounds2d> previous_extent_;  ///< Prior bounds needed to remove vanished vertices.
    DynamicGraph* dynamic_ = nullptr;  ///< Optional vote and locality policy.
    const TerrainPlanner* terrain_ = nullptr;  ///< Optional measured terrain evidence.
    std::size_t maximum_connections_ = kDefaultMaximumConnections;  ///< Fanout bound; 0 disables.
    SurfaceOptions surface_;  ///< FAR surface geometry constants.
    bool project_edge_endpoints_ = false;  ///< FAR ReprojectEdge trimming is enabled.
    bool use_image_contours_ = false;  ///< Pixel-domain contour detector is enabled.
};
}  // namespace autonomy::planning::planner::vista
