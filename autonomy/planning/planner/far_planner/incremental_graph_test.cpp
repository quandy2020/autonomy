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
 * @file incremental_graph_test.cpp
 * @brief Regression scenarios for skipped map deltas and bounded spatial queries.
 */
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include "autonomy/planning/planner/far_planner/route_planner.hpp"
#include "autonomy/planning/planner/far_planner/graph_msger.hpp"
#include "autonomy/planning/planner/far_planner/graph_planner.hpp"
#include "autonomy/planning/planner/far_planner/contour_graph.hpp"
#include "autonomy/planning/planner/far_planner/contour_polygon.hpp"
#include "autonomy/planning/planner/far_planner/terrain_planner.hpp"

namespace v = autonomy::planning::planner::far_planner;
namespace p = autonomy::perception;
namespace n = autonomy::navigation;
namespace {
/**
 * @brief Keep assertions active in release builds.
 */
void Require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}
/**
 * @brief Invalid input must explicitly reject before replacing accepted state.
 */
template <typename Operation> void Reject(Operation operation) {
    bool rejected = false;
    try { operation(); } catch (const std::exception&) { rejected = true; }
    Require(rejected, "invalid spatial input was accepted");
}
/**
 * @brief Two obstacles expose retained long edges away from both endpoints.
 */
n::GridMap Scene() {
    n::GridMap map(45, 30, .2);
    map.Fill({n::CellState::kFree, 0});
    for (int y = 8; y <= 11; ++y) for (int x = 8; x <= 11; ++x)
        map.Set(x, y, {n::CellState::kOccupied, 0});
    for (int y = 18; y <= 21; ++y) for (int x = 30; x <= 33; ++x)
        map.Set(x, y, {n::CellState::kOccupied, 0});
    return map;
}
/**
 * @brief Locate a genuinely admitted chord which a new midpoint obstacle blocks.
 */
n::CellIndex CrossingCell(const v::VisibilityGraph& graph, const n::GridMap& map) {
    for (const auto& entry : graph.edges) {
        if (!entry.second.valid || entry.second.length < 1.0) continue;
        const auto& a = graph.nodes.at(entry.first.first).pose;
        const auto& b = graph.nodes.at(entry.first.second).pose;
        const auto cell = map.WorldToCell({(a.x + b.x) / 2, (a.y + b.y) / 2, 0});
        if (cell && cell->x > 3 && cell->x < 42 && cell->y > 2 && cell->y < 27 &&
            map.At(cell->x, cell->y).state == n::CellState::kFree) return *cell;
    }
    throw std::runtime_error("scene supplied no interior crossing edge");
}
/**
 * @brief Independently validate every retained valid edge against the current map.
 */
void CheckCurrentEdges(const v::VisibilityGraph& graph, const p::MapReadView& map,
                       const n::SafetyOptions& options) {
    n::GeometrySafety safety(map.grid, options);
    for (const auto& entry : graph.edges) if (entry.second.valid) {
        const auto checked = safety.VerifySegment(graph.nodes.at(entry.first.first).pose,
                                                  graph.nodes.at(entry.first.second).pose);
        if (!checked.safe) throw std::runtime_error(
            "retained visibility edge " + std::to_string(entry.first.first) + ":" +
            std::to_string(entry.first.second) + " revision=" +
            std::to_string(entry.second.validation_revision) + " graph=" +
            std::to_string(graph.geometry_revision) + " view=" +
            std::to_string(map.geometry_revision) + " " + checked.reason + " reversed_safe=" +
            std::to_string(safety.VerifySegment(graph.nodes.at(entry.first.second).pose,
                                                graph.nodes.at(entry.first.first).pose).safe));
        Require(safety.VerifySegment(graph.nodes.at(entry.first.second).pose,
                                     graph.nodes.at(entry.first.first).pose).safe,
                "undirected edge did not certify the reverse traversal");
    }
}
/**
 * @brief Skipping a producer revision cannot make its obstacle disappear from graph validation.
 */
void MissedDelta(bool missing_regions) {
    auto map = Scene(); p::MapReader reader;
    n::SafetyOptions options; options.robot_radius = .05; options.horizontal_margin = 0;
    v::FarRoutePlanner planner(options, 150);
    const auto initial = reader.Read(map, 1, 0, 1); planner.Update(initial);
    const auto before = planner.GraphSnapshot();
    const auto crossing = CrossingCell(before, map);
    map.Set(crossing.x, crossing.y, {n::CellState::kOccupied, 0});
    auto latest = reader.Read(map, 2, 0, 2);
    if (missing_regions) {
        latest.dirty_regions.clear();
    } else {
        /*
         * Revision 2 is intentionally not delivered. Revision 3 reports only
         * a distant change, while the immutable grid still includes the obstacle.
         */
        map.Set(42, 2, {n::CellState::kOccupied, 0});
        latest = reader.Read(map, 3, 0, 3);
    }
    const auto stats = planner.Update(latest);
    Require(stats.full_refresh, "lost difference continuity did not trigger full refresh");
    const auto graph = planner.GraphSnapshot();
    CheckCurrentEdges(graph, latest, options);
    std::size_t retained = 0;
    for (const auto& entry : before.nodes) retained += graph.nodes.count(entry.first);
    Require(retained > 0, "full refresh unnecessarily replaced every contour identity");
    planner.Update(initial);
    Require(planner.GraphSnapshot().geometry_revision == latest.geometry_revision,
            "late producer revision rolled back the graph");
}
/**
 * @brief Consecutive deltas retain locality, blocked edges reconnect, and repeats only forward evidence.
 */
void ConsecutiveDelta() {
    auto map = Scene(); p::MapReader reader;
    n::SafetyOptions options; options.robot_radius = .05; options.horizontal_margin = 0;
    v::FarRoutePlanner planner(options, 150);
    const auto initial = reader.Read(map, 1, 0, 1); planner.Update(initial);
    const auto before = planner.GraphSnapshot();
    const auto crossing = CrossingCell(before, map);
    map.Set(crossing.x, crossing.y, {n::CellState::kOccupied, 0});
    const auto blocked = reader.Read(map, 2, 0, 2);
    const auto changed = planner.Update(blocked);
    Require(!changed.full_refresh && changed.invalidated_edges > 0,
            "consecutive bounded difference lost local edge invalidation");
    Require(changed.revalidated_edges < before.edges.size(),
            "local update needlessly validated the entire original graph");
    CheckCurrentEdges(planner.GraphSnapshot(), blocked, options);
    map.Set(crossing.x, crossing.y, {n::CellState::kFree, 0});
    const auto restored = reader.Read(map, 3, 0, 3);
    Require(planner.Update(restored).reconnected_edges > 0,
            "removing an obstacle did not reconsider blocked edges");
    CheckCurrentEdges(planner.GraphSnapshot(), restored, options);
    const auto repeated = reader.Read(map, 4, 0, 4);
    const auto unchanged = planner.Update(repeated);
    Require(!unchanged.full_refresh && unchanged.revalidated_edges == 0 &&
            planner.GraphSnapshot().observation_watermark == 4,
            "unchanged geometry did not preserve the evidence-only update path");
}

/**
 * @brief Repeated bounded deltas must stay within the node budget and keep routing.
 */
void LongRunStability() {
    auto map = Scene();
    p::MapReader reader;
    n::SafetyOptions options;
    options.robot_radius = .05;
    options.horizontal_margin = 0;
    v::FarRoutePlanner planner(options, 150);
    for (int frame = 1; frame <= 40; ++frame) {
        map.Set(42, 2, {frame % 2 ? n::CellState::kOccupied : n::CellState::kFree, 0});
        const auto view = reader.Read(map, frame, 0, frame);
        const auto stats = planner.Update(view, {2.6, .65, 0.0});
        Require(!stats.candidate_limit_reached,
                "long run hit the vertex budget unexpectedly");
        Require(planner.GraphSnapshot().nodes.size() <= 150,
                "long run exceeded the configured vertex budget");
        if (frame % 10 == 0) {
            Require(planner.CreateRoute({2.6, .65, 0.0}, {7.0, 2.0, 0.0}).success,
                    "long run lost the reference route");
        }
    }
}

/**
 * @brief A changing same-epoch window removes vanished vertices and keeps surviving identities.
 */
void ChangingExtent() {
    auto map = Scene(); p::MapReader reader;
    n::SafetyOptions options; options.robot_radius = .05; options.horizontal_margin = 0;
    v::FarRoutePlanner planner(options, 150);
    auto view = reader.Read(map, 1, 0, 1); planner.Update(view);
    const auto original = planner.GraphSnapshot();
    auto smaller = std::make_shared<n::GridMap>(20, 30, .2);
    for (int y = 0; y < smaller->height(); ++y)
        for (int x = 0; x < smaller->width(); ++x) smaller->Set(x, y, map.At(x, y));
    view.grid = smaller; ++view.geometry_revision; view.dirty_regions.clear();
    Require(planner.Update(view).full_refresh, "window shrink did not force full geometry refresh");
    const auto shrunk = planner.GraphSnapshot();
    std::size_t retained = 0;
    for (const auto& entry : shrunk.nodes) {
        Require(smaller->WorldToCell(entry.second.pose).has_value(), "vanished-window vertex survived");
        retained += original.nodes.count(entry.first);
    }
    Require(retained > 0, "window shrink reset surviving contour identities");
    CheckCurrentEdges(shrunk, view, options);
}
/**
 * @brief A rejected large replacement must preserve the previously indexed edge.
 */
void RejectedIndexReplacement() {
    v::EdgeSpatialIndex index;
    v::VisibilityEdge edge; edge.id = {1, 2}; edge.bounds = {.1, .1, .5, .5};
    index.Insert(edge);
    auto invalid = edge; invalid.bounds = {0, 0, 10000, 10000};
    Reject([&] { index.Insert(invalid); });
    Require(index.Query(edge.bounds).count(edge.id) == 1,
            "rejected replacement removed the accepted edge");
}
/**
 * @brief Large queries remain exact without iterating an unbounded rectangle of empty buckets.
 */
void SpatialNumerics() {
    v::EdgeSpatialIndex index;
    v::VisibilityEdge edge; edge.id = {1, 2}; edge.bounds = {-4, -3, -2, -1};
    index.Insert(edge);
    Require(index.Query({-2, -1, 0, 0}).count(edge.id) == 1, "closed boundary lost a negative-coordinate edge");
    Require(index.Query({-1e100, -1e100, 1e100, 1e100}).count(edge.id) == 1,
            "wide query did not preserve exact intersections");
    auto invalid = edge; invalid.bounds.min_x = std::numeric_limits<double>::quiet_NaN();
    Reject([&] { index.Insert(invalid); });
    Reject([&] { index.Query({1, 0, -1, 1}); });
    invalid.bounds = {1e100, 1e100, 1e100, 1e100};
    Reject([&] { index.Insert(invalid); });
    Require(index.Query(edge.bounds).count(edge.id) == 1, "numerical rejection corrupted accepted index");
    edge.bounds = {1, 1, 2, 2}; index.Insert(edge);
    Require(index.Query({-4, -3, -2, -1}).empty(), "edge replacement retained old bucket references");
    index.Erase(edge.id); Require(index.Query({1, 1, 2, 2}).empty(), "erased edge survived query");
}
/**
 * @brief Malformed deltas are rejected before changing a usable graph.
 */
void DeltaPreflight() {
    auto map = Scene(); p::MapReader reader;
    n::SafetyOptions options; options.robot_radius = .05; options.horizontal_margin = 0;
    v::FarRoutePlanner planner(options, 150);
    const auto initial = reader.Read(map, 1, 0, 1); planner.Update(initial);
    auto invalid = initial; ++invalid.geometry_revision;
    invalid.dirty_regions = {{1, 1, std::numeric_limits<double>::infinity(), 2}};
    Reject([&] { planner.Update(invalid); });
    Require(planner.GraphSnapshot().geometry_revision == initial.geometry_revision,
            "malformed delta changed graph provenance");
    invalid = initial; invalid.frame_id = "other_map";
    Reject([&] { planner.Update(invalid); });
    invalid = initial; invalid.footprint_inflated = !initial.footprint_inflated;
    Reject([&] { planner.Update(invalid); });
    invalid = initial;
    invalid.grid = std::make_shared<n::GridMap>(45, 30, .25);
    Reject([&] { planner.Update(invalid); });
    invalid = initial;
    invalid.grid = std::make_shared<n::GridMap>(45, 30, .2, .01, 0);
    Reject([&] { planner.Update(invalid); });
    const auto graph = planner.GraphSnapshot();
    Require(graph.nodes.size() > 0 && graph.geometry_revision == initial.geometry_revision,
            "rejected geometry contract destroyed accepted graph");
    CheckCurrentEdges(graph, initial, options);
    auto next_epoch = initial; ++next_epoch.map_epoch;
    next_epoch.footprint_inflated = true;
    Require(planner.Update(next_epoch).full_refresh &&
            planner.GraphSnapshot().map_epoch == next_epoch.map_epoch,
            "new epoch did not permit a legitimate footprint contract change");
    planner.Update(initial);
    Require(planner.GraphSnapshot().map_epoch == next_epoch.map_epoch,
            "late old-epoch view rolled back footprint admission");
}
/**
 * @brief FAR style votes keep a new edge pending until it is confirmed twice.
 */
void VoteWindowSemantics() {
    v::DynamicGraphOptions options;
    options.votes_size = 10;
    v::DynamicGraph dynamic(options);
    v::VisibilityEdge edge;
    Require(!dynamic.VoteMajority(edge), "an empty vote window cannot admit an edge");
    dynamic.RecordVote(&edge, true);
    Require(dynamic.VoteMajority(edge),
            "FAR admits an edge on its first valid observation");
    dynamic.RecordVote(&edge, false);
    Require(!dynamic.VoteMajority(edge),
            "one blocked vote must break a two-vote majority");
    dynamic.RecordVote(&edge, true);
    Require(dynamic.VoteMajority(edge),
            "a renewed valid observation restores the majority");
    for (int i = 0; i < 6; ++i) dynamic.RecordVote(&edge, false);
    Require(!dynamic.VoteMajority(edge),
            "a blocked majority must retire the edge");
    Require(!dynamic.VoteMajority(edge, true),
            "the strict goal majority must stay false for a blocked window");
}
/**
 * @brief Only the latest observations may keep a blocked chord admitted.
 */
void VoteWindowEvictsOldEvidence() {
    for (const unsigned capacity : {10u, v::kMaximumVoteWindow}) {
        v::DynamicGraphOptions options;
        options.votes_size = capacity;
        v::DynamicGraph dynamic(options);
        v::VisibilityEdge edge;
        for (unsigned i = 0; i < capacity; ++i) {
            dynamic.RecordVote(&edge, true);
            dynamic.RecordContourVote(&edge, true);
        }
        for (unsigned i = 0; i < capacity; ++i) {
            dynamic.RecordVote(&edge, false);
            dynamic.RecordContourVote(&edge, false);
            Require(edge.confirmations == capacity - i - 1 &&
                    edge.contour_sum == capacity - i - 1,
                    "blocked vote must immediately replace the oldest admission");
        }
        Require(edge.rejections == capacity && !dynamic.VoteMajority(edge) &&
                    !dynamic.ContourMajority(edge, true),
                "a fully blocked window must retire both kinds of connectivity");
    }
}

/** @brief edge_deletion_votes retires an edge only after consecutive blocks. */
void DeletionVotes() {
    v::DynamicGraphOptions options;
    options.votes_size = 10;
    options.deletion_votes = 3;
    v::DynamicGraph dynamic(options);
    v::VisibilityEdge edge;
    for (int i = 0; i < 5; ++i) dynamic.RecordVote(&edge, true);
    dynamic.RecordVote(&edge, false);
    dynamic.RecordVote(&edge, false);
    Require(dynamic.VoteMajority(edge) && !dynamic.Deleted(edge),
            "two blocked observations must not retire a three-vote policy");
    dynamic.RecordVote(&edge, false);
    Require(dynamic.Deleted(edge),
            "the configured consecutive block count must retire the edge");
}

void GoalAdjustmentRespectsRadius() {
    n::GridMap grid(20, 20, .2);
    grid.Fill({n::CellState::kFree, 0});
    grid.Set(10, 10, {n::CellState::kOccupied, 0});
    p::MapReader reader;
    constexpr double radius = .15;
    v::FarRoutePlannerOptions options;
    options.safety.robot_radius = .05;
    options.safety.horizontal_margin = 0;
    options.goal_adjust_radius = radius;
    v::FarRoutePlanner planner(options);
    planner.Update(reader.Read(grid, 1, 0, 1));
    const auto result = planner.CreateRoute(grid.CellCenter(3, 3), grid.CellCenter(10, 10));
    Require(!result.success && !result.goal_adjusted,
            "no free cell center lies inside the goal adjustment radius");
}

/**
 * @brief Grid fallback keeps the requested start and supersedes a partial route.
 */
void GridFallbackPreservesRouteContract() {
    n::GridMap grid(30, 20, .2);
    grid.Fill({n::CellState::kFree, 0});
    for (int y = 0; y < 20; ++y) {
        if (y < 8 || y > 11) grid.Set(15, y, {n::CellState::kOccupied, 0});
    }
    p::MapReader reader;
    const auto map = reader.Read(grid, 1, 0, 1);
    v::VisibilityGraph graph;
    v::VisibilityNode reachable;
    reachable.id = 1;
    reachable.pose = grid.CellCenter(5, 4);
    graph.nodes.emplace(reachable.id, reachable);
    v::FarRoutePlannerOptions options;
    options.safety.robot_radius = .05;
    options.safety.horizontal_margin = 0;
    v::GraphPlanner planner;
    const n::Pose2d start{.01, .7, 0};
    const auto goal = grid.CellCenter(24, 3);

    const auto geometry = std::make_shared<v::EdgeValidator>(map, options.safety);
    const auto route = planner.PathToGoal(graph, map, geometry, options, start, goal, {});
    Require(route.success && route.used_grid_fallback && !route.attempted &&
                route.attempted_distance == 0,
            "a complete grid route supersedes the partial visibility route");
    Require(n::Distance(route.path.poses.front(), start) < 1e-9 &&
                n::Distance(route.path.poses.back(), goal) < 1e-9,
            "grid fallback keeps both requested endpoints after start anchoring");
    double length = 0;
    for (std::size_t i = 1; i < route.path.poses.size(); ++i) {
        length += n::Distance(route.path.poses[i - 1], route.path.poses[i]);
    }
    Require(std::abs(route.length - length) < 1e-9,
            "reported length includes the start-to-anchor segment");
}

/**
 * @brief Contour vertices carry FAR style classes and stable contour identities.
 */
void ContourClasses() {
    auto map = Scene(); p::MapReader reader;
    n::SafetyOptions options; options.robot_radius = .05; options.horizontal_margin = 0;
    v::FarRoutePlanner planner(options, 150);
    planner.Update(reader.Read(map, 1, 0, 1), {2.0, 2.0, 0.0});
    const auto graph = planner.GraphSnapshot();
    Require(!graph.nodes.empty(), "scene produced no contour vertices");
    std::size_t convex = 0, identified = 0;
    for (const auto& entry : graph.nodes) {
        convex += entry.second.direct == v::ContourDirect::kConvex ? 1 : 0;
        identified += entry.second.contour_id ? 1 : 0;
    }
    Require(convex > 0, "obstacle corners were not classified convex");
    Require(identified > 0, "contour vertices carry no obstacle identity");
    Require(!graph.polygons.empty(), "closed obstacle polygons were not extracted");
    for (const auto& entry : graph.nodes) {
        if (entry.second.contour_id)
            Require(graph.polygons.count(entry.second.contour_id) > 0,
                    "contour vertex references a missing closed polygon");
    }
}

/** @brief The hull drops interior points and keeps the planar outer corners. */
void ConvexHull() {
    const std::vector<v::Pose2d> vertices = {
        {0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {2.0, 2.0, 0.0},
        {0.0, 2.0, 0.0}, {1.0, 1.0, 0.0}, {1.0, 0.0, 0.0}};
    const auto hull = v::PolygonGeometry::ConvexHull(vertices);
    Require(hull.size() == 4, "convex hull retained an interior or collinear point");
    Require(hull[0].x == 0.0 && hull[0].y == 0.0,
            "convex hull did not start at the lower-left corner");
}
/**
 * @brief A walled goal yields a FAR style attempted path instead of silence.
 */
void AttemptedPath() {
    n::GridMap map(40, 20, .2);
    map.Fill({n::CellState::kFree, 0});
    for (int y = 0; y < 20; ++y) for (int x = 19; x <= 20; ++x)
        map.Set(x, y, {n::CellState::kOccupied, 0});
    p::MapReader reader;
    n::SafetyOptions options; options.robot_radius = .05; options.horizontal_margin = 0;
    v::FarRoutePlanner planner(options, 150);
    planner.Update(reader.Read(map, 1, 0, 1));
    const auto route = planner.CreateRoute({2.6, 0.65, 0.0}, {7.0, 2.0, 0.0});
    Require(!route.success, "wall-separated goal was reported as a verified route");
    Require(route.attempted, "wall-separated goal produced no attempted path");
    Require(route.path.poses.size() >= 2, "attempted path has fewer than two poses");
}

/**
 * @brief Measured voxels block a corridor the planar grid still calls free.
 */
void TerrainCorridor() {
    n::GridMap map(60, 20, .2);
    map.Fill({n::CellState::kFree, 0});
    p::MapReader reader;
    auto view = reader.Read(map, 1, 0, 1);

    /*
     * Only the measured volume attests 3D terrain.
     */
    view.has_height_evidence = false;
    auto volume = std::make_shared<p::ObservedVolumeView>();
    volume->map_epoch = view.map_epoch;
    volume->geometry_revision = view.geometry_revision;
    volume->origin = Eigen::Vector3d{0, 0, 0};
    volume->dimensions = Eigen::Vector3i{60, 20, 20};
    volume->resolution = .2;
    auto voxels = std::make_shared<std::vector<p::ObservedVoxel>>();
    for (int x = 20; x < 40; ++x) {
        for (int y = 0; y < 20; ++y) {
            p::ObservedVoxel voxel;
            voxel.index = Eigen::Vector3i{x, y, 1};
            voxel.state = p::ObservedVoxelState::kOccupied;
            voxels->push_back(voxel);
        }
    }
    volume->voxels = voxels;
    view.observed_volume = volume;
    n::SafetyOptions safety;
    safety.robot_radius = .05;
    safety.horizontal_margin = 0;
    safety.robot_height = .6;
    safety.vertical_margin = .05;
    v::TerrainPlanner planner;
    planner.Update(view, {1.0, 2.0, 0.0}, safety);
    Require(planner.HasEvidence(), "measured voxels did not provide terrain evidence");
    Require(planner.OccupiedCells() > 0, "voxel wall produced no terrain cells");
    Require(planner.SegmentFeasible({1.0, 1.0, 0.0}, {3.0, 1.0, 0.0}),
            "terrain corridor rejected a free chord before the wall");
    Require(!planner.SegmentFeasible({1.0, 2.0, 0.0}, {10.0, 2.0, 0.0}),
            "terrain corridor crossed a measured voxel wall");
    v::TerrainPlannerOptions disabled;
    disabled.enabled = false;
    v::TerrainPlanner planar(disabled);
    planar.Update(view, {1.0, 2.0, 0.0}, safety);
    Require(!planar.HasEvidence(), "disabled terrain planner still admitted evidence");
    Require(planar.SegmentFeasible({1.0, 2.0, 0.0}, {10.0, 2.0, 0.0}),
            "disabled terrain planner rejected a chord");
}

/**
 * @brief FAR deletion votes keep a briefly blocked edge before invalidating it.
 */
void VoteWindowGraph() {
    auto map = Scene();
    p::MapReader reader;
    n::SafetyOptions options;
    options.robot_radius = .05;
    options.horizontal_margin = 0;
    v::DynamicGraphOptions dynamic;
    dynamic.votes_size = 10;
    v::FarRoutePlanner planner(options, 150, 1, 2.0, 0.5, 5, dynamic);
    planner.Update(reader.Read(map, 1, 0, 1));
    const auto initial = planner.GraphSnapshot();
    v::EdgeId target{};
    v::Pose2d target_a{};
    v::Pose2d target_b{};
    n::CellIndex crossing{};
    bool found = false;
    for (const auto& entry : initial.edges) {
        if (!entry.second.valid) continue;
        const auto& a = initial.nodes.at(entry.first.first).pose;
        const auto& b = initial.nodes.at(entry.first.second).pose;
        const auto cell = map.WorldToCell({(a.x + b.x) / 2, (a.y + b.y) / 2, 0});
        if (!cell || map.At(cell->x, cell->y).state != n::CellState::kFree) continue;
        if (cell->x < 4 || cell->y < 4 || cell->x > 40 || cell->y > 25) continue;
        target = entry.first;
        target_a = a;
        target_b = b;
        crossing = *cell;
        found = true;
        break;
    }
    Require(found, "scene supplied no admitted edge with a free midpoint");
    Require(planner.RecordTraversal(initial.map_epoch, {target_a, target_b}),
            "test supplied a previous execution corridor through the chord");
    map.Set(crossing.x, crossing.y, {n::CellState::kOccupied, 0});
    const auto blocked = reader.Read(map, 2, 0, 2);
    planner.Update(blocked);
    auto graph = planner.GraphSnapshot();
    Require(graph.edges.count(target) && !graph.edges.at(target).valid,
            "current geometry vetoes an edge even inside a previous traversal corridor");
    const auto blocked_votes = graph.edges.at(target).vote_count;
    planner.Update(blocked);
    Require(planner.GraphSnapshot().edges.at(target).vote_count == blocked_votes,
            "another query on the same snapshot cannot manufacture a vote");
    map.Set(crossing.x, crossing.y, {n::CellState::kFree, 0});
    planner.Update(reader.Read(map, 3, 0, 3));
    graph = planner.GraphSnapshot();
    Require(graph.edges.count(target) && graph.edges.at(target).valid,
            "a renewed valid observation must restore the edge");
    Require(n::Distance(graph.nodes.at(target.first).pose, target_a) < .5 &&
            n::Distance(graph.nodes.at(target.second).pose, target_b) < .5,
            "vote window changed the retained chord endpoints");
}

/**
 * @brief Ordered contours expose FAR surface directions and chain shortcuts.
 */
void ContourGraphTest() {
    auto map = Scene();
    p::MapReader reader;
    n::SafetyOptions options;
    options.robot_radius = .05;
    options.horizontal_margin = 0;
    v::FarRoutePlanner planner(options, 150);
    planner.Update(reader.Read(map, 1, 0, 1));
    const auto graph = planner.GraphSnapshot();
    const auto contours = v::ContourGraph::Build(graph);
    Require(!contours.empty(), "closed contours produced no ordered chains");
    std::size_t ordered_nodes = 0;
    for (const auto& contour : contours) {
        ordered_nodes += contour.nodes.size();
        for (double parameter : contour.parameters)
            Require(parameter >= 0.0 && parameter < 1.0,
                    "contour parameter escaped its normalized range");
        for (std::size_t i = 0; i < contour.nodes.size(); ++i) {
            const auto directions = v::ContourGraph::SurfaceAt(contour, i);
            if (contour.pillar) continue;
            Require(directions.valid, "non-pillar contour vertex lost its surface directions");
            const double first = std::hypot(directions.first_x, directions.first_y);
            const double second = std::hypot(directions.second_x, directions.second_y);
            Require(std::abs(first - 1.0) < 1e-9 && std::abs(second - 1.0) < 1e-9,
                    "surface directions are not unit vectors");
        }
        if (contour.nodes.size() >= 2 && !contour.pillar) {
            Require(v::ContourGraph::AdjacentOnContour(
                        contour, contour.nodes[0], contour.nodes[1]),
                    "ordered neighbours are not adjacent on the contour");
            Require(v::ContourGraph::ChainWithinChord(
                        contour, contour.nodes[0], contour.nodes[1], .6),
                    "adjacent contour vertices failed the chord shortcut test");
        }
    }
    Require(ordered_nodes > 0, "no graph vertex joined an ordered contour");
}

/**
 * @brief Native graph exchange replaces FAR graph_msger for saved/remote graphs.
 */
void GraphExchange() {
    auto map = Scene();
    p::MapReader reader;
    n::SafetyOptions options;
    options.robot_radius = .05;
    options.horizontal_margin = 0;
    v::FarRoutePlanner planner(options, 150);
    planner.Update(reader.Read(map, 1, 0, 1));
    const auto graph = planner.GraphSnapshot();
    const std::string payload = v::ExportGraph(graph);
    v::VisibilityGraph imported;
    const auto first = v::ImportGraph(payload, .05, &imported);
    Require(first.nodes_added == graph.nodes.size(),
            "graph import did not recreate every vertex");
    Require(imported.nodes.size() == graph.nodes.size(),
            "graph import vertex count differs from the source");
    Require(imported.edges.size() == graph.edges.size(),
            "graph import edge count differs from the source");
    const auto second = v::ImportGraph(payload, .05, &imported);
    Require(second.nodes_added == 0 && second.nodes_merged == graph.nodes.size(),
            "re-import must merge onto existing identities");
    Require(second.edges_merged == graph.edges.size(),
            "re-import must merge existing chord evidence instead of discarding it");
    Require(imported.nodes.size() == graph.nodes.size(),
            "re-import duplicated vertices");
}

/**
 * @brief Two robots can fuse independently observed graph regions by position.
 */
void MultiRobotGraphMerge() {
    auto full = Scene();
    n::GridMap left(25, 30, .2);
    for (int y = 0; y < left.height(); ++y) {
        for (int x = 0; x < left.width(); ++x) left.Set(x, y, full.At(x, y));
    }
    p::MapReader full_reader;
    p::MapReader left_reader;
    n::SafetyOptions safety;
    safety.robot_radius = .05;
    safety.horizontal_margin = 0;
    v::FarRoutePlanner robot_a(safety, 200);
    v::FarRoutePlanner robot_b(safety, 200);
    robot_a.Update(full_reader.Read(full, 1, 0, 1));
    robot_b.Update(left_reader.Read(left, 1, 0, 1));
    const auto local = robot_b.GraphSnapshot();
    v::VisibilityGraph merged = local;
    const auto first = v::ImportGraph(
        v::ExportGraph(robot_a.GraphSnapshot()), .05, &merged);
    Require(first.nodes_added > 0 && merged.nodes.size() > local.nodes.size(),
            "remote robot graph did not contribute new vertices");
    const auto second = v::ImportGraph(
        v::ExportGraph(robot_a.GraphSnapshot()), .05, &merged);
    Require(second.nodes_added == 0 && merged.nodes.size() ==
                local.nodes.size() + first.nodes_added,
            "repeated multi-robot exchange duplicated identities");
}

/** @brief Imported non-coverage evidence must not erase local coverage flags. */
void GraphEvidenceMerge() {
    v::VisibilityGraph local;
    v::VisibilityNode node;
    node.id = 1;
    node.pose = {1.0, 1.0, 0.0};
    node.direct = v::ContourDirect::kConvex;
    node.active = true;
    node.covered = true;
    node.finalized = true;
    node.observation_count = 4;
    local.nodes[1] = node;
    const std::string remote =
        "FARGRAPH 3\nNODES 1\nN 1 1 1 1 0 0 1 0 0 0 0 0\nEDGES 0\n";
    v::ImportGraph(remote, .05, &local);
    Require(local.nodes.at(1).active && local.nodes.at(1).covered &&
                local.nodes.at(1).finalized &&
                local.nodes.at(1).observation_count == 4,
            "remote bare vertex erased local state evidence");
}

/**
 * @brief ChainWithinChord admits adjacent and wrapped chain neighbours.
 */
void ContourChainChord() {
    v::OrderedContour contour;
    contour.id = 1;
    contour.nodes = {1, 2, 3, 4};
    contour.positions = {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0},
                         {1.0, 1.0, 0.0}, {0.0, 1.0, 0.0}};
    contour.polygon = contour.positions;
    Require(v::ContourGraph::ChainWithinChord(contour, 1, 2, 0.6),
            "adjacent contour vertices must form a chain shortcut");
    Require(v::ContourGraph::ChainWithinChord(contour, 1, 4, 0.6),
            "the wrapped chain neighbour must be admitted");
    Require(!v::ContourGraph::ChainWithinChord(contour, 1, 3, 0.1),
            "opposite vertices need a wider cylinder");
}

/**
 * @brief FAR contour_votes are an independent strict-majority window.
 */
void ContourVoteWindow() {
    v::DynamicGraph dynamic;
    v::VisibilityEdge edge;
    Require(!dynamic.ContourMajority(edge), "an empty contour window cannot admit");
    dynamic.RecordContourVote(&edge, true);
    Require(dynamic.ContourMajority(edge),
            "a first valid contour observation admits the shortcut");
    dynamic.RecordContourVote(&edge, false);
    Require(dynamic.ContourMajority(edge),
            "one blocked vote keeps the strict majority at two votes");
    dynamic.RecordContourVote(&edge, false);
    Require(!dynamic.ContourMajority(edge),
            "two blocked votes break the three-vote strict majority");
    dynamic.RecordContourVote(&edge, true);
    dynamic.RecordContourVote(&edge, true);
    Require(dynamic.ContourMajority(edge),
            "renewed valid observations restore the contour majority");
}

/**
 * @brief FAR frontier_votes requires consistent observations before a flag.
 */
void FrontierVotes() {
    n::GridMap map(40, 30, .2);
    map.Fill({n::CellState::kUnknown, 0});
    for (int y = 5; y <= 24; ++y)
        for (int x = 5; x <= 34; ++x)
            map.Set(x, y, {n::CellState::kFree, 0});
    map.Set(20, 15, {n::CellState::kOccupied, 0});
    p::MapReader reader;
    n::SafetyOptions options;
    options.robot_radius = .05;
    options.horizontal_margin = 0;
    v::DynamicGraphOptions dynamic;
    dynamic.finalize_votes = 2;
    v::FarRoutePlanner planner(options, 300, 1, 2.0, 0.5, 5, dynamic);
    planner.Update(reader.Read(map, 1, 0, 1));
    std::size_t first = 0;
    for (const auto& entry : planner.GraphSnapshot().nodes) first += entry.second.frontier ? 1 : 0;
    Require(first == 0, "one observation must not expose a frontier vertex");
    map.Set(6, 6, {n::CellState::kOccupied, 0});
    planner.Update(reader.Read(map, 2, 0, 2));
    std::size_t second = 0;
    for (const auto& entry : planner.GraphSnapshot().nodes) second += entry.second.frontier ? 1 : 0;
    Require(second > 0, "two consistent observations must expose frontier vertices");
}

/**
 * @brief FAR TopoFilterContours keeps only contours that enclose the robot.
 */
void TopologyFilter() {
    n::GridMap map(60, 40, .2);
    map.Fill({n::CellState::kFree, 0});
    for (int x = 10; x <= 40; ++x) {
        map.Set(x, 10, {n::CellState::kOccupied, 0});
        map.Set(x, 30, {n::CellState::kOccupied, 0});
    }
    for (int y = 10; y <= 30; ++y) {
        map.Set(10, y, {n::CellState::kOccupied, 0});
        map.Set(40, y, {n::CellState::kOccupied, 0});
    }

    /*
     * A free-standing table inside the room is not part of the enclosing
     * contour and must be filtered out of the global graph.
     */
    for (int y = 18; y <= 20; ++y)
        for (int x = 20; x <= 22; ++x)
            map.Set(x, y, {n::CellState::kOccupied, 0});
    p::MapReader reader;
    n::SafetyOptions options;
    options.robot_radius = .05;
    options.horizontal_margin = 0;
    v::FarRoutePlannerOptions route_options;
    route_options.safety = options;
    route_options.maximum_nodes = 200;
    route_options.topology_filter = true;
    v::FarRoutePlanner planner(route_options);
    planner.Update(reader.Read(map, 1, 0, 1), {5.0, 4.0, 0.0});
    const auto graph = planner.GraphSnapshot();
    bool encloses_robot = false;
    bool table_present = false;
    for (const auto& entry : graph.polygons) {
        const auto& polygon = entry.second;
        encloses_robot = encloses_robot || polygon.robot_inside;
        const auto& bounds = polygon.bounds;
        if (polygon.perimeter <= 3.0 &&
            bounds.min_x >= 3.9 && bounds.max_x <= 4.7 &&
            bounds.min_y >= 3.5 && bounds.max_y <= 4.3) {
            table_present = true;
        }
    }
    Require(encloses_robot, "no retained contour encloses the robot");
    Require(!table_present,
            "topology filter must drop the free-standing table contour");
    std::size_t valid_edges = 0;
    for (const auto& edge : graph.edges) {
        if (edge.second.valid) ++valid_edges;
    }
    Require(valid_edges > 0,
            "window boundary must not reject every chord inside the topology graph");
}

/**
 * @brief Geometry parity with FAR ContourSurfDirs and IsOutReducedDirs.
 */
void FarSurfaceParity() {
    v::SurfaceDirections dirs;
    dirs.valid = true;
    dirs.first_x = 1.0;
    dirs.first_y = 0.0;
    dirs.second_x = 0.0;
    dirs.second_y = 1.0;
    const double exact = std::cos(0.0);
    Require(v::ContourGraph::LeavesSurface(1.0, -1.0, dirs, v::ContourDirect::kConvex, exact),
            "FAR must admit the along-wall wedge");
    Require(v::ContourGraph::LeavesSurface(-1.0, 1.0, dirs, v::ContourDirect::kConvex, exact),
            "FAR must admit the opposite along-wall wedge");
    Require(!v::ContourGraph::LeavesSurface(1.0, 1.0, dirs, v::ContourDirect::kConvex, exact),
            "FAR must reject the into-obstacle wedge");
    Require(!v::ContourGraph::LeavesSurface(-1.0, -1.0, dirs, v::ContourDirect::kConvex, exact),
            "FAR must reject the straight-out wedge");
    v::OrderedContour contour;
    contour.id = 7;
    contour.nodes = {1, 2, 3, 4};
    contour.positions = {{1.0, 1.0, 0.0}, {2.0, 1.0, 0.0},
                         {2.0, 2.0, 0.0}, {1.0, 2.0, 0.0}};
    contour.polygon = {{1.2, 1.2, 0.0}, {1.8, 1.2, 0.0},
                       {1.8, 1.8, 0.0}, {1.2, 1.8, 0.0}};
    v::SurfaceOptions options;
    options.nav_clear_distance = .3;
    options.leaf_size = .2;
    options.near_distance = 0.4;
    Require(v::ContourGraph::Covers(dirs, v::ContourDirect::kConvex,
                                    -1.0, -1.0, 1.0, options),
            "convex coverage wedge must admit the free-space anchor");
    Require(!v::ContourGraph::Covers(dirs, v::ContourDirect::kConvex,
                                     1.0, 1.0, 1.0, options),
            "convex coverage wedge must reject the obstacle-side anchor");
    const auto surface = v::ContourGraph::SurfaceAt(contour, 0, options);
    Require(surface.valid, "square contour lost its surface tangents");
    Require(v::ContourGraph::ClassifyConvexity(contour, 0, surface, options) ==
                v::ContourDirect::kConvex,
            "a square obstacle corner must classify convex");
}

/**
 * @brief A successful route records the corridor FAR uses as trajectory links.
 */
void TrajectoryCorridor() {
    auto map = Scene();
    p::MapReader reader;
    n::SafetyOptions options;
    options.robot_radius = .05;
    options.horizontal_margin = 0;
    v::FarRoutePlanner planner(options, 150);
    planner.Update(reader.Read(map, 1, 0, 1));
    const auto route = planner.CreateRoute({2.6, 0.65, 0.0}, {7.0, 2.0, 0.0});
    Require(route.success, "free-scene route failed before recording traversal");
    Require(!planner.dynamic_graph().HasTraversal(),
            "route generation cannot manufacture executed traversal");
    Require(!planner.RecordTraversal(route.map_epoch + 1, route.path.poses),
            "execution in a different alignment epoch cannot change the corridor");
    Require(planner.RecordTraversal(route.map_epoch, route.path.poses) &&
                planner.dynamic_graph().HasTraversal(),
            "explicit measured execution updates the corridor");
    Require(route.path.poses.size() >= 2, "traversed corridor has fewer than two poses");
    Require(planner.dynamic_graph().InTrajectoryCorridor(
                route.path.poses[0], route.path.poses[1]),
            "adjacent route poses are outside their own corridor");
    Require(!planner.dynamic_graph().InTrajectoryCorridor(
                {1.0, 20.0, 0.0}, {2.0, 20.0, 0.0}),
            "an unrelated chord was reported inside the traversed corridor");
}
/**
 * @brief A cloud-only obstacle must affect both graph and grid search.
 */
void ScanOverlayAtSameMapRevision() {
    n::GridMap map(30, 20, .2);
    map.Fill({n::CellState::kFree, 0});
    p::MapReader reader;
    const auto view = reader.Read(map, 1, 0, 1);
    v::FarRoutePlannerOptions options;
    options.safety.robot_radius = .05;
    options.safety.horizontal_margin = 0;
    v::FarRoutePlanner planner(options);
    const auto start = map.CellCenter(5, 5);
    const auto goal = map.CellCenter(24, 5);
    planner.Update(view, start);
    Require(planner.CreateRoute(start, goal).success, "free map must admit the route");
    const auto original = planner.Evidence();
    Require(original.has_value(), "free map publishes provenance");

    std::vector<v::Point3d> wall;
    for (int y = 0; y < map.height(); ++y) {
        const auto cell = map.CellCenter(15, y);
        wall.push_back({cell.x, cell.y, 0});
    }
    planner.scan_handler().FeedPoints(wall, false);
    const auto insertion = planner.Update(view, start);
    Require(!insertion.full_refresh, "native lattice uses a bounded scan dirty region");
    const auto blocked = planner.CreateRoute(start, goal);
    Require(!blocked.success && blocked.evidence &&
                blocked.geometry_revision == original->geometry_revision &&
                blocked.evidence->observation_revision > original->observation_revision,
            "a transient wall vetoes the route without fabricating a map revision");

    planner.scan_handler().FeedPoints({}, false);
    const auto removal = planner.Update(view, start);
    Require(!removal.full_refresh, "scan clearance also uses the dirty region");
    Require(planner.CreateRoute(start, goal).success,
            "cleared scan occupancy restores the original free route");
}

/** @brief FAR RAY/SCAN ordering exposes a nearer point occluding a farther one. */
void ScanDynamicObstacle() {
    v::ScanHandlerOptions options;
    options.terrain_range = 5.0;
    options.voxel_size = .1;
    options.ceil_height = 1.0;
    v::ScanHandler scan(options);
    scan.SetMapFrame("map", 1);
    scan.SetRobotPose(0.0, 0.0, 0.0);
    /*
     * Process the farther return first: its RAY passes through the nearer
     * voxel, which is then marked SCAN. The nearer return is therefore
     * visible as a dynamic obstruction relative to the farther ray.
     */
    scan.FeedPoints({{2.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, true);
    Require(!scan.DynamicObstacles().empty(),
            "a nearer scan point must mark the farther point's voxel as RAY");
}

/**
 * @brief Hole polygons block only their boundary; solid ones block their interior.
 */
void PolygonHoleClearance() {
    n::GridMap map(40, 40, .2);
    map.Fill({n::CellState::kFree, 0});
    v::ContourPolygon solid;
    solid.id = 1;
    solid.vertices = {{0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {2.0, 2.0, 0.0}, {0.0, 2.0, 0.0}};
    v::ContourPolygon hole = solid;
    hole.id = 2;
    hole.hole = true;
    for (auto& vertex : hole.vertices) {
        vertex.x += 4.0;
        vertex.y += 4.0;
    }
    std::map<std::uint64_t, v::ContourPolygon> polygons{{1, solid}, {2, hole}};
    Require(!v::SegmentClearOfPolygons({1.0, 1.0, 0.0}, {3.0, 3.0, 0.0}, polygons, map,
                                       true, false),
            "a solid polygon must reject a chord from its interior");
    Require(v::SegmentClearOfPolygons({5.0, 5.0, 0.0}, {5.6, 5.6, 0.0}, polygons, map,
                                      true, false),
            "a hole polygon must allow chords inside its free interior");
    Require(!v::SegmentClearOfPolygons({5.0, 5.0, 0.0}, {1.0, 1.0, 0.0}, polygons, map,
                                       true, false),
            "a chord crossing a hole boundary must be rejected");
}

/**
 * @brief Moving odometry seeds persistent FAR internavigation points.
 */
void TrajectoryNavpoints() {
    auto map = Scene();
    p::MapReader reader;
    v::FarRoutePlannerOptions options;
    options.safety.robot_radius = .05;
    options.safety.horizontal_margin = 0;
    options.maximum_nodes = 150;
    options.topology_filter = true;
    v::FarRoutePlanner planner(options);
    planner.Update(reader.Read(map, 1, 0, 1), {2.6, 0.65, 0.0});
    planner.Update(reader.Read(map, 2, 0, 2), {3.8, 0.65, 0.0});
    const auto graph = planner.GraphSnapshot();
    std::size_t navpoints = 0;
    for (const auto& entry : graph.nodes) {
        if (!entry.second.navpoint) continue;
        ++navpoints;
        Require(entry.second.active && entry.second.covered && entry.second.finalized,
                "navpoint must be active, covered and finalized");
        bool connected = false;
        for (const auto& edge : graph.edges) {
            if (!edge.second.valid) continue;
            if (edge.first.first == entry.first || edge.first.second == entry.first) {
                connected = true;
                break;
            }
        }
        Require(connected, "FAR internavigation point has no valid link");
    }
    Require(navpoints >= 2, "moving robot did not seed FAR internavigation points");
    v::VisibilityGraph imported;
    v::ImportGraph(v::ExportGraph(graph), 0.05, &imported);
    std::size_t imported_navpoints = 0;
    for (const auto& entry : imported.nodes) {
        if (entry.second.navpoint) ++imported_navpoints;
    }
    Require(imported_navpoints == navpoints,
            "graph exchange did not preserve FAR internavigation points");
    for (const auto& entry : imported.nodes) {
        if (entry.second.navpoint) {
            Require(entry.second.active && entry.second.covered &&
                        entry.second.finalized,
                    "FARGRAPH did not preserve navpoint state flags");
        }
    }
}

/** @brief Node observations drive the explicit active/finalized state model. */
void NodeStateFlags() {
    auto map = Scene();
    p::MapReader reader;
    v::FarRoutePlannerOptions options;
    options.safety.robot_radius = .05;
    options.safety.horizontal_margin = 0;
    options.maximum_nodes = 200;
    v::FarRoutePlanner planner(options);
    planner.Update(reader.Read(map, 1, 0, 1), {2.6, .65, 0.0});
    auto first = planner.GraphSnapshot();
    bool saw_active = false;
    for (const auto& entry : first.nodes) {
        if (entry.second.active) saw_active = true;
    }
    Require(saw_active, "near vertices did not become active");
    map.Set(42, 2, {n::CellState::kOccupied, 0});
    auto second_view = reader.Read(map, 2, 0, 2);
    second_view.dirty_regions.clear();  // force one complete re-observation
    planner.Update(second_view, {2.6, .65, 0.0});
    const auto second = planner.GraphSnapshot();
    bool saw_finalized = false;
    for (const auto& entry : second.nodes) {
        if (entry.second.observation_count >= 2 && entry.second.finalized) {
            saw_finalized = true;
        }
    }
    Require(saw_finalized,
            "a re-observed vertex did not reach the finalize threshold");
}

/**
 * @brief FAR near/wide membership follows the robot while activation persists.
 */
void NearWideActivation() {
    auto map = Scene();
    p::MapReader reader;
    v::FarRoutePlannerOptions options;
    options.safety.robot_radius = .05;
    options.safety.horizontal_margin = 0;
    options.maximum_nodes = 200;
    options.dynamic.near_distance = 2.0;
    options.dynamic.wide_distance = 3.0;
    v::FarRoutePlanner planner(options);
    const auto view = reader.Read(map, 1, 0, 1);
    planner.Update(view, {2.6, .65, 0.0});
    const auto first = planner.GraphSnapshot();
    v::NodeId probe = 0;
    for (const auto& entry : first.nodes) {
        if (entry.second.near_node && entry.second.active) {
            probe = entry.first;
            break;
        }
    }
    Require(probe != 0, "near subset contained no active contour vertex");
    planner.Update(view, {8.0, 5.0, 0.0});
    const auto second = planner.GraphSnapshot();
    const auto retained = second.nodes.find(probe);
    Require(retained != second.nodes.end(), "robot motion removed a retained vertex");
    Require(retained->second.active,
            "FAR IsActivateNavNode must keep an observed vertex active");
    Require(!retained->second.near_node && !retained->second.wide_near,
            "near/wide membership did not follow the new robot pose");
}

/**
 * @brief FAR clear_dumper_thred keeps a missed contour vertex for four passes.
 */
void ClearDumperVotes() {
    auto map = Scene();
    p::MapReader reader;
    n::SafetyOptions safety;
    safety.robot_radius = .05;
    safety.horizontal_margin = 0;
    v::FarRoutePlanner planner(safety, 200);
    planner.Update(reader.Read(map, 1, 0, 1));
    const auto initial = planner.GraphSnapshot();
    v::NodeId probe = 0;
    for (const auto& entry : initial.nodes) {
        const v::Pose2d& pose = entry.second.pose;
        if (pose.x > 1.0 && pose.x < 3.0 && pose.y > 1.0 && pose.y < 3.0) {
            probe = entry.first;
            break;
        }
    }
    Require(probe != 0, "fixture contained no vertex on the removable obstacle");
    for (int y = 8; y <= 11; ++y) {
        for (int x = 8; x <= 11; ++x) {
            map.Set(x, y, {n::CellState::kFree, 0});
        }
    }
    auto first_miss = reader.Read(map, 2, 0, 2);
    first_miss.dirty_regions.clear();
    planner.Update(first_miss, {2.0, 2.0, 0.0});
    Require(planner.GraphSnapshot().nodes.count(probe) == 1,
            "first contour miss cleared a vertex immediately");
    for (int revision = 3; revision <= 6; ++revision) {
        auto missed = reader.Read(map, revision, 0, revision);
        missed.dirty_regions.clear();
        planner.Update(missed, {2.0, 2.0, 0.0});
    }
    Require(planner.GraphSnapshot().nodes.count(probe) == 0,
            "vertex survived more than clear_dumper_thred contour misses");
}

}  // namespace

/**
 * @brief Run portable production algorithms; baseline selects only bounded known failures.
 */
int main(int argc, char** argv) {
    const bool baseline = argc > 1 && std::string(argv[1]) == "--baseline";
    int failures = 0;
    std::vector<std::pair<const char*, std::function<void()>>> tests{
        {"skipped_delta", [] { MissedDelta(false); }},
        {"missing_dirty_regions", [] { MissedDelta(true); }},
        {"rejected_index_replacement", RejectedIndexReplacement}};
    if (!baseline) {
        tests.emplace_back("spatial_numerics", SpatialNumerics);
        tests.emplace_back("delta_preflight", DeltaPreflight);
        tests.emplace_back("consecutive_delta", ConsecutiveDelta);
        tests.emplace_back("long_run_stability", LongRunStability);
        tests.emplace_back("changing_extent", ChangingExtent);
        tests.emplace_back("vote_window_semantics", VoteWindowSemantics);
        tests.emplace_back("vote_window_evicts_old_evidence", VoteWindowEvictsOldEvidence);
        tests.emplace_back("deletion_votes", DeletionVotes);
        tests.emplace_back("goal_adjustment_respects_radius", GoalAdjustmentRespectsRadius);
        tests.emplace_back("grid_fallback_route_contract", GridFallbackPreservesRouteContract);
        tests.emplace_back("contour_classes", ContourClasses);
        tests.emplace_back("convex_hull", ConvexHull);
        tests.emplace_back("attempted_path", AttemptedPath);
        tests.emplace_back("terrain_corridor", TerrainCorridor);
        tests.emplace_back("vote_window_graph", VoteWindowGraph);
        tests.emplace_back("contour_ordering", ContourGraphTest);
        tests.emplace_back("far_surface_parity", FarSurfaceParity);
        tests.emplace_back("topology_filter", TopologyFilter);
        tests.emplace_back("frontier_votes", FrontierVotes);
        tests.emplace_back("contour_vote_window", ContourVoteWindow);
        tests.emplace_back("contour_chain_chord", ContourChainChord);
        tests.emplace_back("polygon_hole_clearance", PolygonHoleClearance);
        tests.emplace_back("graph_exchange", GraphExchange);
        tests.emplace_back("multi_robot_graph_merge", MultiRobotGraphMerge);
        tests.emplace_back("graph_evidence_merge", GraphEvidenceMerge);
        tests.emplace_back("trajectory_corridor", TrajectoryCorridor);
        tests.emplace_back("scan_overlay_same_map_revision", ScanOverlayAtSameMapRevision);
        tests.emplace_back("scan_dynamic_obstacle", ScanDynamicObstacle);
        tests.emplace_back("trajectory_navpoints", TrajectoryNavpoints);
        tests.emplace_back("node_state_flags", NodeStateFlags);
        tests.emplace_back("near_wide_activation", NearWideActivation);
        tests.emplace_back("clear_dumper_votes", ClearDumperVotes);
    }
    for (const auto& test : tests) {
        try { test.second(); std::cout << "PASS " << test.first << '\n'; }
        catch (const std::exception& error) { ++failures; std::cerr << "FAIL " << test.first << ": " << error.what() << '\n'; }
    }
    return failures ? 1 : 0;
}
