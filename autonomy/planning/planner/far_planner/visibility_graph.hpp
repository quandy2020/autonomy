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
 * @file visibility_graph.hpp
 * @brief Incremental route graph identities and source-specific evidence provenance.
 */
#pragma once

#include <algorithm>
#include <bitset>
#include <cstdint>
#include <map>
#include <vector>

#include "autonomy/common/observation/data/map_reader.hpp"
#include "autonomy/planning/planner/far_planner/far_planner_constants.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
using Pose2d = autonomy::navigation::Pose2d;
using Bounds2d = perception::Bounds2d;
using NodeId = std::uint64_t;
using EdgeId = std::pair<NodeId, NodeId>;
/**
 * @brief Canonical undirected edge identity, independent of endpoint order.
 */
inline EdgeId EdgeKey(NodeId a, NodeId b) { return {std::min(a,b),std::max(a,b)}; }
/**
 * @brief Contour free direction, matching FAR planner's NodeFreeDirect classes.
 */
enum class ContourDirect {
    /**
     * @brief Not classifiable from the current neighbourhood.
     */
    kUnknown = 0,

    /**
     * @brief One blocked quadrant: an outside corner.
     */
    kConvex = 1,

    /**
     * @brief Three blocked quadrants: an inside corner or doorway edge.
     */
    kConcave = 2,

    /**
     * @brief Two opposite blocked quadrants: an isolated obstacle or pillar.
     */
    kPillar = 3,
};
/**
 * @brief Two signed tangents at one contour vertex, FAR surface directions.
 */
struct SurfaceDirections {
    // False for pillars and isolated vertices.
    bool valid = false;

    // Tangent toward the next vertex on the closed contour.
    double first_x = 1.0;

    // Tangent toward the next vertex, Y component.
    double first_y = 0.0;

    // Tangent toward the previous vertex.
    double second_x = -1.0;

    // Tangent toward the previous vertex, Y component.
    double second_y = 0.0;
};
/**
 * @brief Closed obstacle boundary in the map frame, matching FAR's contour polygon.
 */
struct ContourPolygon {
    // Component identity: minimum linear cell index.
    std::uint64_t id = 0;

    // Closed boundary, counter-clockwise in the map frame.
    std::vector<Pose2d> vertices;

    // World-frame extent used for incremental replacement.
    Bounds2d bounds;

    // Closed boundary length, meters.
    double perimeter = 0;

    // Small isolated obstacle, FAR's pillar contour.
    bool pillar = false;

    // Traced cycle encloses free space (a window hole).
    bool hole = false;

    // Current robot pose lies inside this boundary.
    bool robot_inside = false;

    /*
     * Contour of the world background: the occupied component that reaches the
     * map border. FAR only ever holds local contours, where every contour is a
     * measured obstacle. This component instead wraps the whole map, so its
     * polyline is not a usable visibility obstacle.
     */
    bool background = false;
};
/**
 * @brief Persistent obstacle-contour vertex and its latest geometric validation.
 */
struct VisibilityNode {
    // Stable planner-owned vertex identity.
    NodeId id = 0;

    // World-grid vertex pose.
    Pose2d pose;

    // Geometry revision used by the last validation.
    std::uint64_t validation_revision = 0;

    // FAR-compatible free direction.
    ContourDirect direct = ContourDirect::kUnknown;

    // Obstacle contour identity (minimum component cell).
    std::uint64_t contour_id = 0;

    // Vertex touches unmapped space.
    bool frontier = false;

    // Vertex lies on the mapped-area boundary.
    bool boundary = false;

    // FAR is_navpoint internav vertex along the executed trajectory.
    bool navpoint = false;

    // FAR is_active: vertex participates in the robot's current local set.
    bool active = false;

    // FAR is_near_nodes: vertex lies in the current navigation neighbourhood.
    bool near_node = false;

    // FAR is_wide_near: vertex lies in the wide local neighbourhood.
    bool wide_near = false;

    // FAR is_covered: free/navpoint vertex has confirmed coverage.
    bool covered = false;

    // FAR is_finalized: enough observations classified this vertex.
    bool finalized = false;

    // Number of observations used by the native finalize policy.
    unsigned observation_count = 0;

    // Consecutive local contour misses, FAR clear_dumper_count.
    unsigned clear_dumper_count = 0;

    // FAR MapHandler terrain height of the vertex, metres.
    double height = 0.0;

    // Ordered contour tangents, refreshed each revision.
    SurfaceDirections surface;
};
/**
 * @brief Retained route edge, including blocked edges needed for future restoration.
 */
struct VisibilityEdge {
    // Canonical endpoint pair.
    EdgeId id;

    // Route chord length, meters.
    double length = 0;

    // Validated route-model clearance, meters.
    double clearance = 0;

    // World region used for dirty-region intersection queries.
    Bounds2d bounds;

    // Current route-model admission; not a motion safety permit.
    bool valid = false;

    // Last route-model validation revision.
    std::uint64_t validation_revision = 0;

    // Consecutive geometrically valid observations (FAR edge votes).
    unsigned confirmations = 0;

    // Consecutive blocked observations.
    unsigned rejections = 0;

    // Consecutive blocked observations used by deletion_votes.
    unsigned blocked_streak = 0;

    // Minimum measured floor-to-ceiling gap, metres.
    double vertical_clearance = 0;

    // True when measured terrain evidence gated this edge.
    bool terrain_checked = false;

    // Endpoints share one ordered obstacle contour.
    bool contour_edge = false;

    // Both endpoints lie in the traversed corridor.
    bool trajectory_edge = false;

    // Endpoints share a non-pillar contour.
    bool contour_candidate = false;

    // FAR vote window, 1 valid and 0 blocked.
    std::bitset<kMaximumVoteWindow> votes{};

    // FAR contour vote window.
    std::bitset<kMaximumVoteWindow> contour_votes{};

    // Occupied contour vote slots.
    unsigned char contour_count = 0;

    // Next contour slot.
    unsigned char contour_head = 0;

    // Valid contour votes.
    unsigned contour_sum = 0;

    // Occupied vote slots.
    unsigned char vote_count = 0;

    // Next slot to overwrite.
    unsigned char vote_head = 0;

    // Number of valid votes in the window.
    unsigned vote_sum = 0;
};
/**
 * @brief Planner-owned graph; route connectivity is independent of execution safety.
 */
struct VisibilityGraph {
    // Stable vertex registry.
    std::map<NodeId, VisibilityNode> nodes;

    // Valid and blocked retained connections.
    std::map<EdgeId, VisibilityEdge> edges;

    // Closed obstacle boundaries keyed by component id.
    std::map<std::uint64_t, ContourPolygon> polygons;

    // Coordinate-alignment generation.
    std::uint64_t map_epoch = 0;

    // Route-model geometry consumed by this graph.
    std::uint64_t geometry_revision = 0;

    // Local identity for scan and map evidence.
    std::uint64_t observation_revision = 0;

    // Producer diagnostic watermark.
    std::uint64_t observation_watermark = 0;

    // Actual source prefix received from the map owner.
    perception::ObservationCut observation_cut{};

    // Historical prefix excluded by a verified recovery.
    perception::ObservationCut observation_baseline{};

    // Baseline forwarded by the map integration owner.
    std::uint64_t observation_recovery_generation = 0;
};
/**
 * @brief Per-update work counters; reaching limits does not prove exploration completion.
 */
struct GraphUpdateStats {
    // Newly created contour vertices.
    std::size_t new_nodes = 0;

    // Newly created FAR internav trajectory vertices.
    std::size_t new_navpoints = 0;

    // Removed obsolete vertices.
    std::size_t removed_nodes = 0;

    // Existing connections checked against current geometry.
    std::size_t revalidated_edges = 0;

    // Connections created for newly inserted vertices.
    std::size_t new_edges = 0;

    // Previously valid connections now blocked.
    std::size_t invalidated_edges = 0;

    // Previously blocked connections now valid.
    std::size_t reconnected_edges = 0;

    // Geometrically valid edges still short of confirmation votes.
    std::size_t pending_edges = 0;

    // Some candidate vertices could not be inserted.
    bool candidate_limit_reached = false;

    // All edges were reconsidered because delta continuity was unavailable.
    bool full_refresh = false;

    // Valid edges that shortcut along one ordered contour.
    std::size_t contour_edges = 0;

    // Valid edges inside the last traversed corridor.
    std::size_t trajectory_edges = 0;

    // Valid edges gated by measured terrain evidence.
    std::size_t terrain_checked_edges = 0;

    // Active, covered and finalized vertices after this update.
    std::size_t active_nodes = 0;
    std::size_t near_nodes = 0;
    std::size_t wide_nodes = 0;
    std::size_t covered_nodes = 0;
    std::size_t finalized_nodes = 0;
};
}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
