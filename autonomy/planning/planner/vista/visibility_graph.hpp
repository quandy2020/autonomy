/* Copyright 2026 The Openbot Authors. */
/** @file visibility_graph.hpp
 * @brief Incremental route graph identities and source-specific evidence provenance.
 */
#pragma once

#include <cstdint>
#include <algorithm>
#include <array>
#include <map>
#include <vector>
#include "autonomy/common/observation/data/map_reader.hpp"

namespace autonomy::planning::planner::vista {
using Pose2d = autonomy::navigation::Pose2d;
using Bounds2d = perception::Bounds2d;
using NodeId = std::uint64_t;
using EdgeId = std::pair<NodeId, NodeId>;
/** @brief Canonical undirected edge identity, independent of endpoint order. */
inline EdgeId EdgeKey(NodeId a, NodeId b) { return {std::min(a,b),std::max(a,b)}; }
/** @brief Contour free direction, matching FAR planner's NodeFreeDirect classes. */
enum class ContourDirect {
    kUnknown = 0,  ///< Not classifiable from the current neighbourhood.
    kConvex = 1,   ///< One blocked quadrant: an outside corner.
    kConcave = 2,  ///< Three blocked quadrants: an inside corner or doorway edge.
    kPillar = 3,   ///< Two opposite blocked quadrants: an isolated obstacle or pillar.
};
/** @brief Two signed tangents at one contour vertex, FAR surface directions. */
struct SurfaceDirections {
    bool valid = false;  ///< False for pillars and isolated vertices.
    double first_x = 1.0;  ///< Tangent toward the next vertex on the closed contour.
    double first_y = 0.0;  ///< Tangent toward the next vertex, Y component.
    double second_x = -1.0;  ///< Tangent toward the previous vertex.
    double second_y = 0.0;  ///< Tangent toward the previous vertex, Y component.
};
/** @brief Closed obstacle boundary in the map frame, matching FAR's contour polygon. */
struct ContourPolygon {
    std::uint64_t id = 0;  ///< Component identity: minimum linear cell index.
    std::vector<Pose2d> vertices;  ///< Closed boundary, counter-clockwise in the map frame.
    Bounds2d bounds;  ///< World-frame extent used for incremental replacement.
    double perimeter = 0;  ///< Closed boundary length, meters.
    bool pillar = false;  ///< Small isolated obstacle, FAR's pillar contour.
    bool hole = false;  ///< Traced cycle encloses free space (a window hole).
    bool robot_inside = false;  ///< Current robot pose lies inside this boundary.
};
/** @brief Persistent obstacle-contour vertex and its latest geometric validation. */
struct VisibilityNode {
    NodeId id = 0;  ///< Stable planner-owned vertex identity.
    Pose2d pose;  ///< World-grid vertex pose.
    std::uint64_t validation_revision = 0;  ///< Geometry revision used by the last validation.
    ContourDirect direct = ContourDirect::kUnknown;  ///< FAR-compatible free direction.
    std::uint64_t contour_id = 0;  ///< Obstacle contour identity (minimum component cell).
    bool frontier = false;  ///< Vertex touches unmapped space.
    bool boundary = false;  ///< Vertex lies on the mapped-area boundary.
    SurfaceDirections surface;  ///< Ordered contour tangents, refreshed each revision.
};
/** @brief Retained route edge, including blocked edges needed for future restoration. */
struct VisibilityEdge {
    EdgeId id;  ///< Canonical endpoint pair.
    double length = 0;  ///< Route chord length, meters.
    double clearance = 0;  ///< Validated route-model clearance, meters.
    Bounds2d bounds;  ///< World region used for dirty-region intersection queries.
    bool valid = false;  ///< Current route-model admission; not a motion safety permit.
    std::uint64_t validation_revision = 0;  ///< Last route-model validation revision.
    unsigned confirmations = 0;  ///< Consecutive geometrically valid observations (FAR edge votes).
    unsigned rejections = 0;  ///< Consecutive blocked observations.
    double vertical_clearance = 0;  ///< Minimum measured floor-to-ceiling gap, metres.
    bool terrain_checked = false;  ///< True when measured terrain evidence gated this edge.
    bool contour_edge = false;  ///< Endpoints share one ordered obstacle contour.
    bool trajectory_edge = false;  ///< Both endpoints lie in the traversed corridor.
    bool contour_candidate = false;  ///< Endpoints share a non-pillar contour.
    std::array<std::uint8_t, 32> votes{};  ///< FAR vote window, 1 valid and 0 blocked.
    std::array<std::uint8_t, 32> contour_votes{};  ///< FAR contour vote window.
    unsigned char contour_count = 0;  ///< Occupied contour vote slots.
    unsigned char contour_head = 0;  ///< Next contour slot.
    unsigned contour_sum = 0;  ///< Valid contour votes.
    unsigned char vote_count = 0;  ///< Occupied vote slots.
    unsigned char vote_head = 0;  ///< Next slot to overwrite.
    unsigned vote_sum = 0;  ///< Number of valid votes in the window.
};
/** @brief Planner-owned graph; route connectivity is independent of execution safety. */
struct VisibilityGraph {
    std::map<NodeId, VisibilityNode> nodes;  ///< Stable vertex registry.
    std::map<EdgeId, VisibilityEdge> edges;  ///< Valid and blocked retained connections.
    std::map<std::uint64_t, ContourPolygon> polygons;  ///< Closed obstacle boundaries keyed by component id.
    std::uint64_t map_epoch = 0;  ///< Coordinate-alignment generation.
    std::uint64_t geometry_revision = 0;  ///< Route-model geometry consumed by this graph.
    std::uint64_t observation_watermark = 0;  ///< Producer diagnostic watermark.
    perception::ObservationCut observation_cut{};  ///< Actual source prefix received from the map owner.
    perception::ObservationCut observation_baseline{};  ///< Historical prefix excluded by a verified recovery.
    std::uint64_t observation_recovery_generation = 0;  ///< Baseline forwarded by the map integration owner.
};
/** @brief Per-update work counters; reaching limits does not prove exploration completion. */
struct GraphUpdateStats {
    std::size_t new_nodes = 0;  ///< Newly created contour vertices.
    std::size_t removed_nodes = 0;  ///< Removed obsolete vertices.
    std::size_t revalidated_edges = 0;  ///< Existing connections checked against current geometry.
    std::size_t new_edges = 0;  ///< Connections created for newly inserted vertices.
    std::size_t invalidated_edges = 0;  ///< Previously valid connections now blocked.
    std::size_t reconnected_edges = 0;  ///< Previously blocked connections now valid.
    std::size_t pending_edges = 0;  ///< Geometrically valid edges still short of confirmation votes.
    bool candidate_limit_reached = false;  ///< Some candidate vertices could not be inserted.
    bool full_refresh = false;  ///< All edges were reconsidered because delta continuity was unavailable.
    std::size_t contour_edges = 0;  ///< Valid edges that shortcut along one ordered contour.
    std::size_t trajectory_edges = 0;  ///< Valid edges inside the last traversed corridor.
    std::size_t terrain_checked_edges = 0;  ///< Valid edges gated by measured terrain evidence.
};
}  // namespace autonomy::planning::planner::vista
