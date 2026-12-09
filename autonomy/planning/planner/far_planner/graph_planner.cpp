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
 * @file graph_planner.cpp
 * @brief FAR GraphPlanner PathToGoal over a frozen visibility-graph snapshot.
 */
#include "autonomy/planning/planner/far_planner/graph_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <queue>
#include <set>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include "autonomy/common/logging.hpp"
#include "autonomy/planning/planner/far_planner/contour_graph.hpp"
#include "autonomy/planning/planner/far_planner/edge_validator.hpp"
#include "autonomy/planning/planner/far_planner/polygon_geometry.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

void GraphPlanner::ClearGoalVotes() {
    std::lock_guard<std::mutex> lock(goal_votes_mutex_);
    goal_votes_.clear();
}

void GraphPlanner::ClearMomentum() {
    std::lock_guard<std::mutex> lock(momentum_mutex_);
    recorded_path_.clear();
    momentum_counter_ = 0;
}

bool GraphPlanner::VoteGoalConnection(const GoalKey& key, NodeId node,
                                      bool admitted, unsigned votes_size,
                                      std::uint64_t observation_revision) const {
    std::lock_guard<std::mutex> lock(goal_votes_mutex_);
    if (goal_votes_.size() >= 32 && !goal_votes_.count(key)) {
        goal_votes_.erase(goal_votes_.begin());
    }
    GoalVoteWindow& window = goal_votes_[key][node];
    const std::size_t capacity = std::min<std::size_t>(votes_size, window.votes.size());
    if (capacity == 0) return admitted;
    if (window.count != 0 && observation_revision <= window.observation_revision) {
        return window.sum > window.count / 3;
    }
    window.observation_revision = observation_revision;
    const std::size_t slot = window.head;
    if (window.count == capacity) {
        window.sum -= window.votes[slot];
    } else {
        ++window.count;
    }
    window.votes[slot] = admitted;
    window.head = static_cast<unsigned char>((slot + 1) % capacity);
    if (admitted) ++window.sum;

    /*
     * FAR IsVoteTrue(votes, false): strict 2/3 majority.
     */
    return static_cast<double>(window.sum) >
           std::floor(static_cast<double>(window.count) / 3.0);
}

std::optional<Pose2d> GraphPlanner::FindStartAnchor(const perception::MapReadView& map,
                                                    const EdgeValidator& validator,
                                                    const Pose2d& start) {
    if (!map.grid) return {};
    const auto center = map.grid->WorldToCell(start);
    if (!center) return {};
    const double resolution = map.grid->resolution();

    /*
     * GT occupancy often marks the cell under the chassis as occupied (Habitat
     * furniture). Search nearby free cells even then. PoseSafe (full radius)
     * can reject every free cell at a wall; a second pass keeps the nearest
     * free cell so CreateRoute can still seed the graph.
     */
    constexpr double kMaxAnchorDistance = 4.0;
    const int span =
        std::max(1, static_cast<int>(std::ceil(kMaxAnchorDistance / resolution)));
    auto search = [&](bool require_pose_safe) -> std::optional<Pose2d> {
        std::optional<Pose2d> best;
        double best_distance = std::numeric_limits<double>::infinity();
        for (int dy = -span; dy <= span; ++dy) {
            for (int dx = -span; dx <= span; ++dx) {
                const int x = center->x + dx;
                const int y = center->y + dy;
                if (!map.grid->Contains(x, y) ||
                    map.grid->At(x, y).state != autonomy::navigation::CellState::kFree) {
                    continue;
                }
                auto candidate = map.grid->CellCenter(x, y);
                candidate.yaw = start.yaw;
                const double distance = autonomy::navigation::Distance(start, candidate);
                if (distance > kMaxAnchorDistance + 1e-9 || distance >= best_distance) {
                    continue;
                }
                if (require_pose_safe && !validator.PoseSafe(candidate)) continue;
                best = candidate;
                best_distance = distance;
            }
        }
        return best;
    };
    if (const auto safe = search(true)) return safe;
    return search(false);
}

std::optional<Pose2d> GraphPlanner::FindAdjustedGoal(const perception::MapReadView& map,
                                                     const EdgeValidator& validator,
                                                     const Pose2d& goal, double radius) {
    if (!map.grid || !std::isfinite(radius) || radius <= 0) return std::nullopt;
    const auto cell = map.grid->WorldToCell(goal);
    if (!cell) return std::nullopt;
    const double resolution = map.grid->resolution();
    std::queue<std::pair<int, int>> queue;
    std::set<std::pair<int, int>> seen;
    queue.push({cell->x, cell->y});
    seen.insert({cell->x, cell->y});
    std::optional<Pose2d> best;
    double best_distance = std::numeric_limits<double>::infinity();
    const bool allow_unknown = validator.safety().options().allow_unknown;
    while (!queue.empty()) {
        const auto current = queue.front();
        queue.pop();
        const int x = current.first;
        const int y = current.second;
        if (map.grid->Contains(x, y)) {
            const auto state = map.grid->At(x, y).state;
            if (state == autonomy::navigation::CellState::kFree ||
                (state == autonomy::navigation::CellState::kUnknown && allow_unknown)) {
                auto candidate = map.grid->CellCenter(x, y);
                candidate.yaw = goal.yaw;
                const double distance = autonomy::navigation::Distance(goal, candidate);
                if (distance <= radius && distance < best_distance &&
                    validator.PoseSafe(candidate)) {
                    best_distance = distance;
                    best = candidate;
                }
            }
        }
        const int dx[4] = {1, -1, 0, 0};
        const int dy[4] = {0, 0, 1, -1};
        for (int i = 0; i < 4; ++i) {
            const int nx = x + dx[i];
            const int ny = y + dy[i];
            if (!map.grid->Contains(nx, ny) || seen.count({nx, ny})) continue;
            const auto center = map.grid->CellCenter(nx, ny);
            if (autonomy::navigation::Distance(goal, center) > radius + resolution) continue;
            if (map.grid->At(nx, ny).state == autonomy::navigation::CellState::kOccupied) {
                continue;
            }
            seen.insert({nx, ny});
            queue.push({nx, ny});
        }
    }
    return best;
}

std::vector<Pose2d> GraphPlanner::ShortcutPath(const std::vector<Pose2d>& path,
                                                const EdgeValidator& validator) {
    if (path.size() < 3) return path;
    /*
     * Greedy string pulling: from each retained waypoint, keep the farthest
     * pose whose chord the footprint checker certifies. The scan is bounded by
     * kLookahead so one long corridor cannot turn the pass quadratic in the
     * number of grid cells.
     */
    constexpr std::size_t kLookahead = 96;
    std::vector<Pose2d> result;
    result.reserve(path.size());
    result.push_back(path.front());
    std::size_t current = 0;
    while (current + 1 < path.size()) {
        const std::size_t limit = std::min(path.size() - 1, current + kLookahead);
        std::size_t next = current + 1;
        for (std::size_t candidate = limit; candidate > current + 1; --candidate) {
            const auto checked =
                validator.ValidateFootprint(0, path[current], 1, path[candidate]);
            if (checked.valid) {
                next = candidate;
                break;
            }
        }
        result.push_back(path[next]);
        current = next;
    }
    return result;
}

FarRoute GraphPlanner::PathToGoal(const VisibilityGraph& graph,
                                  const perception::MapReadView& map,
                                  const std::shared_ptr<const EdgeValidator>& geometry,
                                  const FarRoutePlannerOptions& options, const Pose2d& start,
                                  const Pose2d& goal,
                                  const std::function<bool()>& canceled, bool has_scan_overlay) const {
    FarRoute result;
    result.map_epoch = map.map_epoch;
    result.geometry_revision = map.geometry_revision;
    result.path.frame_id = map.frame_id;
    result.evidence = MakeMapEvidence(graph, map.frame_id);
    Pose2d route_goal = goal;
    result.goal_pose = goal;
    auto is_canceled = [&] { return canceled && canceled(); };
    if (is_canceled()) {
        result.canceled = true;
        return result;
    }
    const auto& validator = *geometry;
    /*
     * FAR ContourGraph::ReprojectEdge always pulls both chord ends inward by
     * kProjectDist before the polygon test. Contour vertices sit exactly on the
     * obstacle outline, so an untrimmed chord touches the polygon boundary and
     * every wall-adjacent connection would be rejected.
     */
    const double project_distance =
        has_scan_overlay ? 0.0 : map.grid->resolution();
    auto polygon_clear = [&](const Pose2d& from, const Pose2d& to) {
        Pose2d check_from = from;
        Pose2d check_to = to;
        const double length = autonomy::navigation::Distance(from, to);
        if (project_distance > 0.0 && length > 1e-9) {
            const double trim = std::min(0.4 * length, project_distance);
            if (length > 2.0 * trim) {
                const double ux = (to.x - from.x) / length;
                const double uy = (to.y - from.y) / length;
                check_from = {from.x + ux * trim, from.y + uy * trim, from.yaw};
                check_to = {to.x - ux * trim, to.y - uy * trim, to.yaw};
            }
        }
        return PolygonGeometry::VisibleThrough(check_from, check_to, graph.polygons);
    };
    Pose2d route_start = start;
    if (!validator.PoseSafe(start)) {
        const auto check = validator.safety().VerifyPose(start);
        const auto cell = map.grid->WorldToCell(start);
        AINFO_EVERY(20) << "FAR_ROUTE_START_UNSAFE x=" << start.x << " y=" << start.y
                        << " support=" << (map.startup_support ? 1 : 0)
                        << " reason=" << check.reason << " clearance=" << check.clearance
                        << " cell="
                        << (cell ? static_cast<int>(map.grid->At(cell->x, cell->y).state) : -1)
                        << " footprint_inflated=" << (map.footprint_inflated ? 1 : 0)
                        << " map=" << map.grid->width() << "x" << map.grid->height()
                        << " origin=" << map.grid->origin_x() << "," << map.grid->origin_y();
        if (map.startup_support) {
            AINFO_EVERY(20) << "FAR_ROUTE_SUPPORT center=" << map.startup_support->center_x
                            << "," << map.startup_support->center_y
                            << " radius=" << map.startup_support->radius
                            << " floor=" << map.startup_support->floor_height
                            << " ceiling=" << map.startup_support->ceiling_height;
        }
        const auto anchor = FindStartAnchor(map, validator, start);
        if (anchor) {
            route_start = *anchor;
        } else {
            std::optional<Pose2d> graph_start;
            double best_safe = std::numeric_limits<double>::infinity();
            double best_any = std::numeric_limits<double>::infinity();
            std::optional<Pose2d> any_node;
            constexpr double kMaxGraphStart = 8.0;
            for (const auto& n : graph.nodes) {
                if (n.second.direct == ContourDirect::kConcave) continue;
                const double distance =
                    autonomy::navigation::Distance(start, n.second.pose);
                if (distance > kMaxGraphStart) continue;
                if (distance < best_any) {
                    best_any = distance;
                    any_node = n.second.pose;
                }
                if (validator.PoseSafe(n.second.pose) && distance < best_safe) {
                    best_safe = distance;
                    graph_start = n.second.pose;
                }
            }
            if (!graph_start) graph_start = any_node;
            if (!graph_start) {
                AWARN << "FAR_ROUTE_START_NO_ANCHOR x=" << start.x << " y=" << start.y
                      << " nodes=" << graph.nodes.size();
                return result;
            }
            route_start = *graph_start;
            route_start.yaw = start.yaw;
        }
        AINFO << "FAR_ROUTE_START_ESCAPE anchor=" << route_start.x << ","
              << route_start.y
              << " distance=" << autonomy::navigation::Distance(start, route_start)
              << " pose_safe=" << validator.PoseSafe(route_start);
    }
    if (!validator.PoseSafe(goal)) {
        const auto check = validator.safety().VerifyPose(goal);
        AINFO_EVERY(20) << "FAR_ROUTE_GOAL_UNSAFE x=" << goal.x << " y=" << goal.y
                        << " support=" << (map.startup_support ? 1 : 0)
                        << " reason=" << check.reason << " clearance=" << check.clearance;
        const auto goal_cell = map.grid->WorldToCell(goal);
        const bool goal_cell_blocked =
            goal_cell &&
            (map.grid->At(goal_cell->x, goal_cell->y).state ==
                 autonomy::navigation::CellState::kOccupied ||
             (!options.safety.allow_unknown &&
              map.grid->At(goal_cell->x, goal_cell->y).state ==
                  autonomy::navigation::CellState::kUnknown));
        if (goal_cell_blocked || !validator.StartEscapable(goal)) {
            const auto adjusted =
                FindAdjustedGoal(map, validator, goal, options.goal_adjust_radius);
            if (!adjusted) return result;
            route_goal = *adjusted;
            result.goal_pose = route_goal;
            result.goal_adjusted = true;
            result.goal_adjust_distance = autonomy::navigation::Distance(goal, route_goal);
            AINFO_EVERY(20) << "FAR_ROUTE_GOAL_ADJUSTED from=" << goal.x << "," << goal.y
                            << " to=" << route_goal.x << "," << route_goal.y
                            << " distance=" << result.goal_adjust_distance;
        }
    }
    {
        std::lock_guard<std::mutex> momentum_lock(momentum_mutex_);
        if (recorded_path_.size() >= 2 &&
            autonomy::navigation::Distance(route_goal, last_goal_) <= 1e-6 &&
            autonomy::navigation::Distance(start, last_start_) <= options.momentum_distance &&
            momentum_counter_ < options.momentum_threshold) {
            std::size_t nearest = 0;
            double nearest_distance = std::numeric_limits<double>::infinity();
            for (std::size_t i = 0; i < recorded_path_.size(); ++i) {
                const double distance = autonomy::navigation::Distance(start, recorded_path_[i]);
                if (distance < nearest_distance) {
                    nearest_distance = distance;
                    nearest = i;
                }
            }
            const double remaining =
                autonomy::navigation::Distance(recorded_path_[nearest], recorded_path_.back());
            if (remaining > options.momentum_distance) {
                bool valid = true;
                Pose2d from = start;
                for (std::size_t i = nearest; i < recorded_path_.size(); ++i) {
                    const auto checked =
                        validator.Validate(0, from, 1, recorded_path_[i], project_distance);
                    if (!checked.valid ||
                        !PolygonGeometry::SegmentClear(from, recorded_path_[i], graph.polygons,
                                                       *map.grid,
                                                       options.safety.allow_unknown, false)) {
                        valid = false;
                        break;
                    }
                    from = recorded_path_[i];
                }
                if (valid) {
                    result.path.poses.push_back(start);
                    for (std::size_t i = nearest; i < recorded_path_.size(); ++i) {
                        result.path.poses.push_back(recorded_path_[i]);
                    }
                    result.goal_pose = route_goal;
                    result.goal_adjusted = autonomy::navigation::Distance(route_goal, goal) > 1e-6;
                    result.goal_adjust_distance = autonomy::navigation::Distance(route_goal, goal);
                    result.success = true;
                    result.used_momentum = true;
                    for (std::size_t i = 1; i < result.path.poses.size(); ++i) {
                        result.length += autonomy::navigation::Distance(
                            result.path.poses[i - 1], result.path.poses[i]);
                    }
                    ++momentum_counter_;
                    return result;
                }
            }
        }
    }
    const auto remember_route = [&] {
        if (result.path.poses.size() < 2) return;
        std::lock_guard<std::mutex> lock(momentum_mutex_);
        if (graph.observation_revision < momentum_revision_) return;
        recorded_path_ = result.path.poses;
        last_goal_ = result.goal_pose;
        last_start_ = start;
        momentum_counter_ = 0;
        momentum_revision_ = graph.observation_revision;
    };
    const auto prepend_start = [&] {
        /*
         * A centimetre-scale first segment makes the pure-pursuit lookahead
         * degenerate: the controller repeatedly flips its heading target and
         * spins in place. Drop the start pose when the anchored route already
         * begins there.
         */
        if (autonomy::navigation::Distance(start, route_start) > 1.0e-2) {
            result.path.poses.insert(result.path.poses.begin(), start);
            result.length += autonomy::navigation::Distance(start, route_start);
        }
    };
    if (validator.Validate(0, route_start, std::numeric_limits<NodeId>::max(),
                           route_goal, project_distance).valid &&
        polygon_clear(route_start, route_goal)) {
        if (is_canceled()) {
            result.canceled = true;
            return result;
        }

        /*
         * A valid straight chord attains the Euclidean lower bound.
         */
        result.path.poses = {route_start, route_goal};
        result.length = autonomy::navigation::Distance(route_start, route_goal);
        prepend_start();
        result.success = true;
        remember_route();
        return result;
    }
    const NodeId source = 0;
    const NodeId target = std::numeric_limits<NodeId>::max();
    std::map<NodeId, Pose2d> poses{{source, route_start}, {target, route_goal}};
    std::unordered_map<NodeId, std::vector<std::pair<NodeId, double>>> adjacency;
    adjacency.reserve(graph.nodes.size() + 2);
    auto node_allows = [&](const VisibilityNode& node, const Pose2d& from, const Pose2d& to) {
        if (node.direct == ContourDirect::kConcave) return false;
        if (!node.surface.valid) return true;
        const double distance = autonomy::navigation::Distance(from, to);
        const double noise = ContourGraph::AngleNoiseForDistance(
            distance, options.surface.near_distance, options.surface.angle_noise);
        return ContourGraph::LeavesSurface(to.x - from.x, to.y - from.y, node.surface,
                                           node.direct, std::cos(noise));
    };
    auto node_usable = [&](const VisibilityNode& node) {
        return !options.require_covered_nodes || node.covered ||
               node.navpoint || node.boundary;
    };
    auto connect = [&](NodeId a, NodeId b, double length) {
        adjacency[a].push_back({b, length});
        adjacency[b].push_back({a, length});
    };
    for (const auto& n : graph.nodes) poses[n.first] = n.second.pose;
    for (const auto& e : graph.edges) {
        if (e.second.valid &&
            node_usable(graph.nodes.at(e.first.first)) &&
            node_usable(graph.nodes.at(e.first.second))) {
            connect(e.first.first, e.first.second, e.second.length);
        }
    }
    unsigned source_poly_reject = 0;
    unsigned source_usable_reject = 0;
    unsigned source_dir_reject = 0;
    for (const auto& n : poses) {
        if (is_canceled()) {
            result.canceled = true;
            return result;
        }
        if (n.first == source || n.first == target) continue;
        if (!polygon_clear(route_start, n.second)) {
            ++source_poly_reject;
            continue;
        }
        if (!node_usable(graph.nodes.at(n.first))) {
            ++source_usable_reject;
            continue;
        }
        if (!node_allows(graph.nodes.at(n.first), route_start, n.second)) {
            ++source_dir_reject;
            continue;
        }
        connect(source, n.first, autonomy::navigation::Distance(route_start, n.second));
    }
    AINFO_EVERY(20) << "FAR_ROUTE_SOURCE v2 poly_reject=" << source_poly_reject
                    << " usable_reject=" << source_usable_reject
                    << " dir_reject=" << source_dir_reject;
    std::unordered_set<NodeId> reachable{source};
    reachable.reserve(graph.nodes.size() + 2);
    {
        std::vector<NodeId> frontier{source};
        while (!frontier.empty()) {
            const NodeId current = frontier.back();
            frontier.pop_back();
            const auto edges = adjacency.find(current);
            if (edges == adjacency.end()) continue;
            for (const auto& next : edges->second) {
                if (reachable.insert(next.first).second) frontier.push_back(next.first);
            }
        }
    }
    AINFO_EVERY(20) << "FAR_ROUTE_SEARCH nodes=" << poses.size()
                    << " reachable=" << reachable.size()
                    << " edges=" << graph.edges.size();
    const double resolution = map.grid->resolution();
    const GoalKey goal_key{graph.map_epoch,
        static_cast<long long>(std::llround(route_goal.x / resolution)),
        static_cast<long long>(std::llround(route_goal.y / resolution))};
    for (const auto& n : poses) {
        if (is_canceled()) {
            result.canceled = true;
            return result;
        }
        if (n.first != target && n.first != source) {
            if (!reachable.count(n.first)) continue;
            if (!node_usable(graph.nodes.at(n.first))) continue;
            const bool allowed =
                node_allows(graph.nodes.at(n.first), n.second, route_goal) &&
                polygon_clear(n.second, route_goal);
            const bool majority = VoteGoalConnection(
                goal_key, n.first, allowed, options.dynamic.votes_size, graph.observation_revision);
            if (allowed && majority) {
                connect(target, n.first, autonomy::navigation::Distance(route_goal, n.second));
            }
        }
    }
    /*
     * FAR expands with gscore + Euclidean fgscore. Both costs are
     * non-negative and the heuristic is consistent, so A* keeps the shortest
     * route while inspecting fewer vertices than the former Dijkstra queue.
     */
    AINFO_EVERY(20) << "FAR_ROUTE_GOAL_LINKS links=" << adjacency.count(target)
                    << " usable=" << node_usable(graph.nodes.at(
                           graph.nodes.begin()->first));
    auto heuristic = [&](NodeId id) {
        return autonomy::navigation::Distance(poses.at(id), route_goal);
    };
    using QueueEntry = std::tuple<double, double, NodeId>;
    std::priority_queue<QueueEntry, std::vector<QueueEntry>, std::greater<QueueEntry>> queue;
    std::unordered_map<NodeId, double> distances;
    std::unordered_map<NodeId, NodeId> parent;
    distances.reserve(graph.nodes.size() + 2);
    parent.reserve(graph.nodes.size() + 2);
    distances[source] = 0;
    queue.push({heuristic(source), 0.0, source});
    while (!queue.empty()) {
        if (is_canceled()) {
            result.canceled = true;
            return result;
        }
        auto current = queue.top();
        queue.pop();
        const NodeId current_id = std::get<2>(current);
        const double current_g = std::get<1>(current);
        const auto distance = distances.find(current_id);
        if (distance == distances.end() || current_g != distance->second) continue;
        if (current_id == target) break;
        const auto neighbours = adjacency.find(current_id);
        if (neighbours == adjacency.end()) continue;
        for (const auto& next : neighbours->second) {
            const double d = current_g + next.second;
            if (!distances.count(next.first) || d < distances[next.first]) {
                distances[next.first] = d;
                parent[next.first] = current_id;
                queue.push({d + heuristic(next.first), d, next.first});
            }
        }
    }
    if (distances.count(target)) {
        NodeId n = target;
        std::vector<NodeId> chain;
        while (n != source) {
            chain.push_back(n);
            n = parent.at(n);
        }
        chain.push_back(source);
        std::reverse(chain.begin(), chain.end());
        /*
         * FAR ReconstructPath omits concave vertices from the executed path.
         * Native output keeps the skip only when the replacement chord passes
         * the same polygon and safety checks as a graph edge, so smoothing
         * cannot cut through a corner.
         */
        result.path.poses.reserve(chain.size());
        for (std::size_t index = 0; index < chain.size(); ++index) {
            if (index > 0 && index + 1 < chain.size() &&
                !result.path.poses.empty()) {
                const auto node = graph.nodes.find(chain[index]);
                if (node != graph.nodes.end() &&
                    node->second.direct == ContourDirect::kConcave) {
                    const Pose2d& previous = result.path.poses.back();
                    const Pose2d& next = poses.at(chain[index + 1]);
                    if (validator.Validate(0, previous,
                                           std::numeric_limits<NodeId>::max(),
                                           next, project_distance).valid &&
                        polygon_clear(previous, next)) {
                        continue;
                    }
                }
            }
            result.path.poses.push_back(poses.at(chain[index]));
        }
        prepend_start();
        for (std::size_t index = 1; index < result.path.poses.size(); ++index) {
            result.length += autonomy::navigation::Distance(
                result.path.poses[index - 1], result.path.poses[index]);
        }
        result.success = true;
    } else {
        result.used_grid_fallback = !options.topology_filter;
        /*
         * A covered-only search may intentionally have no goal path. FAR still
         * reports an attempted approach in that case; use the full graph only
         * for that diagnostic path, never to promote an uncovered chord to a
         * successful route.
         */
        std::unordered_map<NodeId, double> attempt_distances = distances;
        std::unordered_map<NodeId, NodeId> attempt_parent = parent;
        if (options.require_covered_nodes) {
            std::unordered_map<NodeId, std::vector<NodeId>> all_adjacency;
            for (const auto& edge : graph.edges) {
                if (!edge.second.valid) continue;
                all_adjacency[edge.first.first].push_back(edge.first.second);
                all_adjacency[edge.first.second].push_back(edge.first.first);
            }
            for (const auto& node : graph.nodes) {
                if (!validator.Validate(source, route_start, node.first, node.second.pose,
                                        project_distance).valid ||
                    !node_allows(node.second, route_start, node.second.pose)) {
                    continue;
                }
                all_adjacency[source].push_back(node.first);
                all_adjacency[node.first].push_back(source);
            }
            attempt_distances.clear();
            attempt_parent.clear();
            std::queue<NodeId> fallback_queue;
            attempt_distances[source] = 0.0;
            fallback_queue.push(source);
            while (!fallback_queue.empty()) {
                const NodeId current = fallback_queue.front();
                fallback_queue.pop();
                for (const NodeId next : all_adjacency[current]) {
                    if (attempt_distances.count(next)) continue;
                    attempt_distances[next] = attempt_distances[current] + 1.0;
                    attempt_parent[next] = current;
                    fallback_queue.push(next);
                }
            }
        }
        std::vector<Pose2d> attempted;
        double best_remaining = std::numeric_limits<double>::infinity();
        NodeId best = std::numeric_limits<NodeId>::max();
        for (const auto& entry : attempt_distances) {
            if (entry.first == source) continue;
            const double remaining = autonomy::navigation::Distance(poses.at(entry.first), goal);
            if (remaining < best_remaining) {
                best_remaining = remaining;
                best = entry.first;
            }
        }
        if (best != std::numeric_limits<NodeId>::max()) {
            NodeId n = best;
            while (n != source) {
                attempted.push_back(poses.at(n));
                n = attempt_parent.at(n);
            }
            attempted.push_back(route_start);
            std::reverse(attempted.begin(), attempted.end());
            if (autonomy::navigation::Distance(start, route_start) > 1e-9) {
                attempted.insert(attempted.begin(), start);
            }
        }
        auto publish_attempt = [&]() {
            if (attempted.empty()) return;
            result.attempted = true;
            result.attempted_distance = best_remaining;
            result.path.poses = std::move(attempted);
            for (std::size_t i = 1; i < result.path.poses.size(); ++i) {
                result.length += autonomy::navigation::Distance(result.path.poses[i - 1],
                                                                result.path.poses[i]);
            }
            AINFO_EVERY(20) << "FAR_ROUTE_ATTEMPTED nodes=" << result.path.poses.size()
                            << " remaining=" << result.attempted_distance;
        };
        if (options.topology_filter) {
            publish_attempt();
        } else {
            autonomy::navigation::ReachabilityField field(
                std::shared_ptr<const autonomy::navigation::GeometrySafety>(geometry, &validator.safety()),
                route_start, 0, canceled);
            auto route = field.PathTo(route_goal);
            if (field.canceled() || is_canceled()) {
                result.canceled = true;
                return result;
            }
            if (!route.poses.empty()) {
                result.path = std::move(route);
                result.success = true;
                for (std::size_t i = 1; i < result.path.poses.size(); ++i) {
                    result.length += autonomy::navigation::Distance(result.path.poses[i - 1],
                                                                    result.path.poses[i]);
                }
                prepend_start();
            } else {
                publish_attempt();
            }
        }
    }
    if (result.success) {
        /*
         * FAR certifies graph chords on the extracted polygons, which is what
         * keeps the graph connected along wall offsets. The published polyline
         * additionally has to be free in the occupancy lattice; when a graph
         * chord cuts measured obstacle cells, rebuild the route from the
         * reachability field instead.
         */
        const auto lattice_certified = [&](const std::vector<Pose2d>& poses) {
            for (std::size_t i = 1; i < poses.size(); ++i) {
                if (!validator.ValidateFootprint(0, poses[i - 1], 1, poses[i])
                         .valid) {
                    return false;
                }
            }
            return true;
        };
        if (!lattice_certified(result.path.poses)) {
            autonomy::navigation::ReachabilityField field(
                std::shared_ptr<const autonomy::navigation::GeometrySafety>(
                    geometry, &validator.safety()),
                route_start, 0, canceled);
            auto route = field.PathTo(route_goal);
            if (!field.canceled() && !route.poses.empty()) {
                result.path = std::move(route);
                result.length = 0.0;
                result.used_grid_fallback = true;
            }
        }
        /*
         * A grid route can repeat a cell once its arc length resolution is
         * coarser than the lattice step. A repeated pose makes the pure-pursuit
         * lookahead divide by zero, so collapse duplicates before publishing.
         */
        {
            std::vector<Pose2d> unique;
            unique.reserve(result.path.poses.size());
            for (const auto& pose : result.path.poses) {
                /*
                 * One millimetre: below any meaningful path resolution, and
                 * above the float noise produced by frame transforms. A pair
                 * that close makes the pure-pursuit lookahead degenerate.
                 */
                if (!unique.empty() &&
                    autonomy::navigation::Distance(unique.back(), pose) <= 1.0e-3) {
                    continue;
                }
                unique.push_back(pose);
            }
            if (unique.size() >= 2) result.path.poses = std::move(unique);
        }
        /*
         * Publish the certified chord chain instead of the sampling lattice.
         */
        if (result.path.poses.size() > 2) {
            result.path.poses = ShortcutPath(result.path.poses, validator);
            result.length = 0.0;
            for (std::size_t i = 1; i < result.path.poses.size(); ++i) {
                result.length += autonomy::navigation::Distance(result.path.poses[i - 1],
                                                                result.path.poses[i]);
            }
        }
        remember_route();
    }
    result.execution_verified = false;
    return result;
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
