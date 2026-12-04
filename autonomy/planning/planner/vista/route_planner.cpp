/* Copyright 2026 The Openbot Authors. */
/** @file route_planner.cpp
 * @brief Map-contract admission and visibility routes without partial graph exposure.
 */
#include "autonomy/planning/planner/vista/route_planner.hpp"
#include "autonomy/planning/planner/vista/contour_polygon.hpp"
#include "autonomy/common/logging.hpp"
#include <algorithm>
#include <limits>
#include <queue>
#include <set>
#include <stdexcept>
#include <utility>

namespace autonomy::planning::planner::vista {
namespace {
/** @brief Copy only evidence belonging to the locked graph/map pair. */
VistaMapEvidence CopyEvidence(const VisibilityGraph& graph, const std::string& frame) {
    return {graph.map_epoch, graph.geometry_revision, graph.observation_watermark,
        graph.observation_cut, graph.observation_baseline,
        graph.observation_recovery_generation, frame};
}
/** @brief Reject malformed views before replacing any accepted graph geometry. */
void ValidateView(const perception::MapReadView& view,
                  const std::optional<perception::MapReadView>& previous) {
    if (!view.grid || !view.map_epoch || !view.geometry_revision ||
        !std::isfinite(view.source_stamp) || view.frame_id.empty() ||
        view.frame_id != view.grid->frame_id())
        throw std::invalid_argument("invalid visibility map view");
    for (const auto& b : view.dirty_regions)
        if (!std::isfinite(b.min_x) || !std::isfinite(b.min_y) ||
            !std::isfinite(b.max_x) || !std::isfinite(b.max_y) ||
            b.min_x > b.max_x || b.min_y > b.max_y)
            throw std::invalid_argument("invalid visibility dirty region");
    if (!previous || previous->map_epoch != view.map_epoch) return;
    if (previous->frame_id != view.frame_id ||
        previous->footprint_inflated != view.footprint_inflated ||
        previous->grid->resolution() != view.grid->resolution() ||
        previous->has_height_evidence != view.has_height_evidence)
        throw std::invalid_argument("visibility geometry contract changed without a new epoch");
    const double resolution = view.grid->resolution();
    for (double offset : {(view.grid->origin_x() - previous->grid->origin_x()) / resolution,
                          (view.grid->origin_y() - previous->grid->origin_y()) / resolution})
        if (!std::isfinite(offset) || std::abs(offset - std::round(offset)) > 1e-6)
            throw std::invalid_argument("visibility grid lattice changed without a new epoch");
}
}  // namespace
namespace {
/** @brief Find a nearby strictly safe pose for a bounded route-start escape. */
std::optional<Pose2d> FindStartAnchor(const perception::MapReadView& map,
                                      const EdgeValidator& validator,
                                      const Pose2d& start) {
  if (!map.grid) return {};
  const auto center = map.grid->WorldToCell(start);
  if (!center) return {};
  const double resolution = map.grid->resolution();
  // A 0.30 m ring can be entirely inside the footprint band in a corner or
  // doorway, which left the route planner with no admissible origin at all.
  // The anchor only seeds the search; the command gate still certifies the
  // actual motion, so a bounded 0.60 m ring keeps the planner usable.
  const int span = std::max(1, static_cast<int>(std::ceil(.60 / resolution)));
  std::optional<Pose2d> best;
  double best_distance = std::numeric_limits<double>::infinity();
  for (int dy = -span; dy <= span; ++dy) for (int dx = -span; dx <= span; ++dx) {
    const int x = center->x + dx, y = center->y + dy;
    if (!map.grid->Contains(x, y) || map.grid->At(x, y).state !=
        autonomy::navigation::CellState::kFree) continue;
    auto candidate = map.grid->CellCenter(x, y);
    candidate.yaw = start.yaw;
    const double distance = autonomy::navigation::Distance(start, candidate);
    if (distance <= 1e-9 || distance > .60 + 1e-9 || distance >= best_distance) continue;
    if (!validator.PoseSafe(candidate)) continue;
    best = candidate; best_distance = distance;
  }
  return best;
}
}  // namespace

namespace {
/** @brief Assemble the canonical option set from the compatibility arguments. */
VistaRoutePlannerOptions MakeOptions(autonomy::navigation::SafetyOptions safety,
                                     std::size_t maximum_nodes,
                                     unsigned edge_confirmation_votes,
                                     double goal_adjust_radius,
                                     double momentum_distance,
                                     unsigned momentum_threshold,
                                     DynamicGraphOptions dynamic,
                                     TerrainPlannerOptions terrain) {
    VistaRoutePlannerOptions options;
    options.safety = std::move(safety);
    options.maximum_nodes = maximum_nodes;
    options.edge_confirmation_votes = edge_confirmation_votes;
    options.goal_adjust_radius = goal_adjust_radius;
    options.momentum_distance = momentum_distance;
    options.momentum_threshold = momentum_threshold;
    options.dynamic = std::move(dynamic);
    options.terrain = std::move(terrain);
    return options;
}
}  // namespace

VistaRoutePlanner::VistaRoutePlanner(VistaRoutePlannerOptions options)
    : options_(std::move(options)),
      dynamic_(options_.dynamic),
      terrain_(options_.terrain),
      updater_({options_.maximum_nodes, kDefaultMaximumEdgeLength,
                options_.edge_confirmation_votes,
                options_.topology_filter
                    ? kDefaultMergeMargin
                    : options_.safety.robot_radius + options_.safety.horizontal_margin,
                options_.topology_filter ? kFarParityFanout : options_.maximum_connections,
                options_.surface, options_.topology_filter,
                options_.use_image_contours}) {
    options_.goal_adjust_radius = std::max(0.0, options_.goal_adjust_radius);
    options_.momentum_distance = std::max(0.0, options_.momentum_distance);
    options_.surface.leaf_size = kDefaultLeafSize;
    options_.surface.angle_noise = kDefaultAngleNoise;
    options_.surface.nav_clear_distance =
        options_.safety.robot_radius + kDefaultLeafSize;
    // FAR MarginAngleNoise uses kNearDist = robot_dim, not the dynamic-graph
    // near-set radius. Using the larger value widened every wedge.
    options_.surface.near_distance = 2.0 * options_.safety.robot_radius;
    updater_.SetSurfaceOptions(options_.surface);
    updater_.SetDynamicGraph(&dynamic_);
    updater_.SetTerrainPlanner(&terrain_);
}

VistaRoutePlanner::VistaRoutePlanner(autonomy::navigation::SafetyOptions safety,
                                     std::size_t maximum_nodes,
                                     unsigned edge_confirmation_votes,
                                     double goal_adjust_radius,
                                     double momentum_distance,
                                     unsigned momentum_threshold,
                                     DynamicGraphOptions dynamic,
                                     TerrainPlannerOptions terrain)
    : VistaRoutePlanner(MakeOptions(std::move(safety), maximum_nodes,
                                    edge_confirmation_votes, goal_adjust_radius,
                                    momentum_distance, momentum_threshold,
                                    std::move(dynamic), std::move(terrain))) {}
bool VistaRoutePlanner::VoteGoalConnection(const GoalKey& key, NodeId node,
                                           bool admitted) const {
    std::lock_guard<std::mutex> lock(goal_votes_mutex_);
    if (goal_votes_.size() > 32) goal_votes_.erase(goal_votes_.begin());
    GoalVoteWindow& window = goal_votes_[key][node];
    const std::size_t capacity =
        std::min<std::size_t>(options_.dynamic.votes_size, window.votes.size());
    if (capacity == 0) return admitted;
    const std::size_t slot = window.head % window.votes.size();
    if (window.count < capacity) {
        window.votes[slot] = admitted ? 1 : 0;
        ++window.count;
        window.head = static_cast<unsigned char>((slot + 1) % window.votes.size());
    } else {
        window.sum -= window.votes[slot];
        window.votes[slot] = admitted ? 1 : 0;
        window.head = static_cast<unsigned char>((slot + 1) % window.votes.size());
    }
    if (admitted) ++window.sum;
    // FAR IsVoteTrue(votes, false): strict 2/3 majority.
    return static_cast<double>(window.sum) >
           std::floor(static_cast<double>(window.count) / 3.0);
}

GraphUpdateStats VistaRoutePlanner::Update(const perception::MapReadView& map) {
    Pose2d center{map.grid ? map.grid->origin_x() + map.grid->width() * map.grid->resolution() * 0.5
                           : 0.0,
                  map.grid ? map.grid->origin_y() + map.grid->height() * map.grid->resolution() * 0.5
                           : 0.0,
                  0.0};
    return UpdateMap(map, center, std::nullopt);
}
GraphUpdateStats VistaRoutePlanner::Update(const perception::MapReadView& map,
                                           const Pose2d& robot) {
    return UpdateMap(map, robot, robot);
}
GraphUpdateStats VistaRoutePlanner::UpdateMap(const perception::MapReadView& map,
                                              const Pose2d& center,
                                              const std::optional<Pose2d>& topology_robot) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (map_ && (map.map_epoch < map_->map_epoch ||
        (map.map_epoch == map_->map_epoch &&
         map.geometry_revision < map_->geometry_revision))) return {};
    ValidateView(map, map_);
    if (options_.topology_filter && map.grid) {
        // FAR Utility defaults for the reference run: kNavClearDist =
        // robot_dim / 2 + voxel, kLeafSize = voxel, kAngleNoise = 15 deg.
        const double resolution = map.grid->resolution();
        options_.surface.nav_clear_distance = options_.safety.robot_radius + resolution;
        options_.surface.leaf_size = resolution;
        options_.surface.angle_noise = 15.0 * 3.14159265358979323846 / 180.0;
        options_.surface.near_distance = 2.0 * options_.safety.robot_radius;
        updater_.SetSurfaceOptions(options_.surface);
    }
    if (!map_ || map.map_epoch != map_->map_epoch) {
        std::lock_guard<std::mutex> goal_lock(goal_votes_mutex_);
        goal_votes_.clear();
    }
    if (!autonomy::navigation::IsFinite(center))
        throw std::invalid_argument("visibility update needs a finite robot pose");
    dynamic_.SetRobotPose(center);
    // Terrain evidence is local: the same snapshot still yields a different
    // corridor window when the robot moves, so the update is repeated here.
    terrain_.Update(map, center, options_.safety);
    // Stage allocating view ownership and safety construction before graph mutation.
    auto pending = map;
    auto safety = options_.safety;
    if (options_.topology_filter) {
        // FAR boundary contours plan through unmapped space; the command gate
        // still certifies real motion.
        safety.allow_unknown = true;
    }
    EdgeValidator validator(map, safety);
    const bool changed_extent = map_ &&
        (map_->grid->origin_x() != map.grid->origin_x() ||
         map_->grid->origin_y() != map.grid->origin_y() ||
         map_->grid->width() != map.grid->width() || map_->grid->height() != map.grid->height());
    const bool full = !ready_ || changed_extent;
    try {
        const bool geometry_changed = !map_ ||
            map.map_epoch != map_->map_epoch ||
            map.geometry_revision != map_->geometry_revision;
        auto stats = updater_.Update(
            map, validator, graph_, full,
            options_.topology_filter ? topology_robot : std::nullopt);
        if (geometry_changed) {
            std::lock_guard<std::mutex> momentum_lock(momentum_mutex_);
            recorded_path_.clear();
            momentum_counter_ = 0;
        }
        map_ = std::move(pending); ready_ = true; return stats;
    } catch (...) {
        // Retain only the admission contract, never route over a partial graph
        // or authorize old free space after receiving a newer blocked snapshot.
        graph_ = {}; updater_.Clear(); terrain_.Clear(); ready_ = false; throw;
    }
}
void VistaRoutePlanner::SetAllowUnknown(bool allow) {
    std::lock_guard<std::mutex> lock(mutex_);
    options_.safety.allow_unknown = allow;
}
VisibilityGraph VistaRoutePlanner::GraphSnapshot() const {
    std::lock_guard<std::mutex> lock(mutex_); return graph_;
}
std::optional<VistaMapEvidence> VistaRoutePlanner::Evidence() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!ready_ || !map_) return {};
    return CopyEvidence(graph_, map_->frame_id);
}
namespace {
/** @brief Reproject a blocked/unknown goal to the nearest safe free cell within a bounded radius. */
std::optional<Pose2d> FindAdjustedGoal(const perception::MapReadView& map,
                                       const EdgeValidator& validator,
                                       const Pose2d& goal, double radius) {
    if (!map.grid || !std::isfinite(radius) || radius <= 0) return std::nullopt;
    const auto cell = map.grid->WorldToCell(goal);
    if (!cell) return std::nullopt;
    const double resolution = map.grid->resolution();
    const int span = static_cast<int>(std::ceil(radius / resolution));
    if (span <= 0) return std::nullopt;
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
                if (validator.PoseSafe(candidate)) {
                    const double distance = autonomy::navigation::Distance(goal, candidate);
                    if (distance < best_distance) {
                        best_distance = distance;
                        best = candidate;
                    }
                }
            } else if (state == autonomy::navigation::CellState::kOccupied) {
                // Occupied cells are never candidates but may seed the search
                // when the requested goal lies inside an obstacle.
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
            if (map.grid->At(nx, ny).state == autonomy::navigation::CellState::kOccupied) continue;
            seen.insert({nx, ny});
            queue.push({nx, ny});
        }
    }
    return best;
}
}  // namespace

VistaRoute VistaRoutePlanner::CreateRoute(const Pose2d& start, const Pose2d& goal,
                                         const std::function<bool()>& canceled) const {
    std::optional<perception::MapReadView> map;
    VisibilityGraph graph;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (ready_) { map = map_; graph = graph_; }
    }
    VistaRoute result;
    if (!map || !autonomy::navigation::IsFinite(start) || !autonomy::navigation::IsFinite(goal)) return result;
    result.map_epoch = map->map_epoch; result.geometry_revision = map->geometry_revision;
    result.path.frame_id = map->frame_id;
    result.evidence = CopyEvidence(graph, map->frame_id);
    Pose2d route_goal = goal;
    result.goal_pose = goal;
    auto is_canceled = [&] { return canceled && canceled(); };
    if (is_canceled()) { result.canceled = true; return result; }
    auto route_safety = options_.safety;
    if (options_.topology_filter) route_safety.allow_unknown = true;
    EdgeValidator validator(*map, route_safety);
    const double project_distance =
        options_.topology_filter ? map->grid->resolution() : 0.0;
    Pose2d route_start = start;
    if (!validator.PoseSafe(start)) {
        const auto check = validator.safety().VerifyPose(start);
        const auto cell = map->grid->WorldToCell(start);
        AINFO_EVERY(20) << "VISTA_ROUTE_START_UNSAFE x=" << start.x
                        << " y=" << start.y << " support="
                        << (map->startup_support ? 1 : 0)
                        << " reason=" << check.reason
                        << " clearance=" << check.clearance
                        << " cell=" << (cell ? static_cast<int>(map->grid->At(cell->x,cell->y).state) : -1)
                        << " footprint_inflated=" << (map->footprint_inflated ? 1 : 0)
                        << " map=" << map->grid->width() << "x" << map->grid->height()
                        << " origin=" << map->grid->origin_x() << "," << map->grid->origin_y();
        if (map->startup_support) {
            AINFO_EVERY(20) << "VISTA_ROUTE_SUPPORT center="
                            << map->startup_support->center_x << ","
                            << map->startup_support->center_y
                            << " radius=" << map->startup_support->radius
                            << " floor=" << map->startup_support->floor_height
                            << " ceiling=" << map->startup_support->ceiling_height;
        }
        // An occupied self-hit on the robot's own cell must not block routing:
        // a nearby strictly safe cell is a valid route origin.
        const auto anchor = FindStartAnchor(*map, validator, start);
        if (!anchor) return result;
        route_start = *anchor;
        AINFO_EVERY(20) << "VISTA_ROUTE_START_ESCAPE anchor="
                        << route_start.x << "," << route_start.y
                        << " distance=" << autonomy::navigation::Distance(start, route_start);
    }
    if (!validator.PoseSafe(goal)) {
        const auto check = validator.safety().VerifyPose(goal);
        AINFO_EVERY(20) << "VISTA_ROUTE_GOAL_UNSAFE x=" << goal.x
                        << " y=" << goal.y << " support="
                        << (map->startup_support ? 1 : 0)
                        << " reason=" << check.reason
                        << " clearance=" << check.clearance;
        // A 2D route may terminate inside the same bounded near-field deficit
        // that is admissible for the start; the command gate remains the
        // authority for actual motion. A goal cell that is explicitly occupied
        // or unknown is never admissible and must be reprojected.
        const auto goal_cell = map->grid->WorldToCell(goal);
        const bool goal_cell_blocked = goal_cell &&
            (map->grid->At(goal_cell->x, goal_cell->y).state ==
                 autonomy::navigation::CellState::kOccupied ||
             (!options_.safety.allow_unknown &&
              map->grid->At(goal_cell->x, goal_cell->y).state ==
                  autonomy::navigation::CellState::kUnknown));
        if (goal_cell_blocked || !validator.StartEscapable(goal)) {
            const auto adjusted = FindAdjustedGoal(*map, validator, goal,
                                                   options_.goal_adjust_radius);
            if (!adjusted) return result;
            route_goal = *adjusted;
            result.goal_pose = route_goal;
            result.goal_adjusted = true;
            result.goal_adjust_distance = autonomy::navigation::Distance(goal, route_goal);
            AINFO_EVERY(20) << "VISTA_ROUTE_GOAL_ADJUSTED from=" << goal.x << ","
                            << goal.y << " to=" << route_goal.x << ","
                            << route_goal.y << " distance=" << result.goal_adjust_distance;
        }
    }
    // FAR momentum navigation: if the robot advanced only a little and the
    // previous path is still fully valid, reuse its suffix instead of rebuilding.
    {
        std::lock_guard<std::mutex> momentum_lock(momentum_mutex_);
        if (recorded_path_.size() >= 2 &&
            autonomy::navigation::Distance(route_goal, last_goal_) <= 1e-6 &&
            autonomy::navigation::Distance(start, last_start_) <= options_.momentum_distance &&
            momentum_counter_ < options_.momentum_threshold) {
            std::size_t nearest = 0;
            double nearest_distance = std::numeric_limits<double>::infinity();
            for (std::size_t i = 0; i < recorded_path_.size(); ++i) {
                const double distance = autonomy::navigation::Distance(start, recorded_path_[i]);
                if (distance < nearest_distance) { nearest_distance = distance; nearest = i; }
            }
            const double remaining = autonomy::navigation::Distance(
                recorded_path_[nearest], recorded_path_.back());
            if (remaining > options_.momentum_distance) {
                bool valid = true;
                Pose2d from = start;
                for (std::size_t i = nearest; i < recorded_path_.size(); ++i) {
                    const auto checked = validator.Validate(0, from, 1, recorded_path_[i], project_distance);
                    if (!checked.valid || !SegmentClearOfPolygons(
                            from, recorded_path_[i], graph.polygons, *map->grid,
                            options_.safety.allow_unknown)) {
                        valid = false;
                        break;
                    }
                    from = recorded_path_[i];
                }
                if (valid) {
                    result.path.poses.push_back(start);
                    for (std::size_t i = nearest; i < recorded_path_.size(); ++i)
                        result.path.poses.push_back(recorded_path_[i]);
                    result.goal_pose = route_goal;
                    result.goal_adjusted =
                        autonomy::navigation::Distance(route_goal, goal) > 1e-6;
                    result.goal_adjust_distance =
                        autonomy::navigation::Distance(route_goal, goal);
                    result.success = true;
                    result.used_momentum = true;
                    for (std::size_t i = 1; i < result.path.poses.size(); ++i)
                        result.length += autonomy::navigation::Distance(
                            result.path.poses[i - 1], result.path.poses[i]);
                    ++momentum_counter_;
                    return result;
                }
            }
        }
    }
    const NodeId source = 0, target = std::numeric_limits<NodeId>::max();
    std::map<NodeId,Pose2d> poses{{source,route_start},{target,route_goal}};
    std::map<NodeId,std::vector<std::pair<NodeId,double>>> adjacency;
    // FAR IsValidConnectToGoal / IsValidConnect apply the contour vertex
    // surface wedge to every start or goal chord, not only to graph edges.
    auto node_allows = [&](const VisibilityNode& node, const Pose2d& from,
                           const Pose2d& to) {
        // FAR IsConvexConnect: a concave vertex never joins a free node.
        if (node.direct == ContourDirect::kConcave) return false;
        if (!node.surface.valid) return true;
        const double distance = autonomy::navigation::Distance(from, to);
        const double noise = ContourOrdering::AngleNoiseForDistance(
            distance, options_.surface.near_distance, options_.surface.angle_noise);
        return ContourOrdering::LeavesSurface(to.x - from.x, to.y - from.y,
                                              node.surface, node.direct, std::cos(noise));
    };
    auto connect = [&](NodeId a, NodeId b, double length) {
        adjacency[a].push_back({b,length}); adjacency[b].push_back({a,length});
    };
    for (const auto& n : graph.nodes) poses[n.first] = n.second.pose;
    for (const auto& e : graph.edges) if (e.second.valid) connect(e.first.first,e.first.second,e.second.length);
    for (const auto& n : poses) {
        if (is_canceled()) { result.canceled = true; return result; }
        if (n.first != source && n.first != target &&
            validator.Validate(source,route_start,n.first,n.second,project_distance).valid &&
            node_allows(graph.nodes.at(n.first), route_start, n.second))
            connect(source,n.first,autonomy::navigation::Distance(route_start,n.second));
    }
    // FAR UpdateGraphTraverability: only vertices reachable from the robot may
    // join the goal; an isolated component must not create a path.
    std::set<NodeId> reachable{source};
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
    for (const auto& n : poses) {
        if (is_canceled()) { result.canceled = true; return result; }
        if (n.first != target && n.first != source) {
            if (!reachable.count(n.first)) continue;
            const bool allowed =
                validator.Validate(target, route_goal, n.first, n.second,
                                   project_distance).valid &&
                node_allows(graph.nodes.at(n.first), n.second, route_goal) &&
                SegmentClearOfPolygons(n.second, route_goal, graph.polygons,
                                       *map->grid, options_.safety.allow_unknown);
            const double resolution = map->grid->resolution();
            const GoalKey goal_key{
                static_cast<long long>(std::llround(route_goal.x / resolution)),
                static_cast<long long>(std::llround(route_goal.y / resolution))};
            const bool majority = VoteGoalConnection(goal_key, n.first, allowed);
            if (allowed && majority)
                connect(target, n.first, autonomy::navigation::Distance(route_goal, n.second));
        }
    }
    // FAR free-navigation: a goal in open space can be reached directly without
    // requiring a contour node between the robot and the goal.
    if (validator.Validate(source, route_start, target, route_goal, project_distance).valid)
        connect(source, target, autonomy::navigation::Distance(route_start, route_goal));
    using QueueEntry = std::pair<double,NodeId>;
    std::priority_queue<QueueEntry,std::vector<QueueEntry>,std::greater<QueueEntry>> queue;
    std::map<NodeId,double> distances; std::map<NodeId,NodeId> parent;
    distances[source] = 0; queue.push({0,source});
    while (!queue.empty()) {
        if (is_canceled()) { result.canceled = true; return result; }
        auto current = queue.top(); queue.pop();
        if (current.first != distances[current.second]) continue;
        if (current.second == target) break;
        for (const auto& next : adjacency[current.second]) {
            const double d = current.first+next.second;
            if (!distances.count(next.first) || d < distances[next.first]) {
                distances[next.first] = d; parent[next.first] = current.second; queue.push({d,next.first});
            }
        }
    }
    if (distances.count(target)) {
        NodeId n = target;
        while (n != source) { result.path.poses.push_back(poses.at(n)); n = parent.at(n); }
        result.path.poses.push_back(route_start); std::reverse(result.path.poses.begin(),result.path.poses.end());
        if (autonomy::navigation::Distance(start, route_start) > 1e-9) {
            result.path.poses.insert(result.path.poses.begin(), start);
            result.length += autonomy::navigation::Distance(start, route_start);
        }
        result.length += distances.at(target); result.success = true;
    } else {
        result.used_grid_fallback = !options_.topology_filter;
        // FAR planner style attempted path: the reachable approach that gets
        // closest to the goal. It is exposed as an attempt, never as success,
        // so callers keep the freedom to reject it.
        std::vector<Pose2d> attempted;
        double best_remaining = std::numeric_limits<double>::infinity();
        NodeId best = std::numeric_limits<NodeId>::max();
        for (const auto& entry : distances) {
            if (entry.first == source) continue;
            const double remaining = autonomy::navigation::Distance(poses.at(entry.first), goal);
            if (remaining < best_remaining) { best_remaining = remaining; best = entry.first; }
        }
        if (best != std::numeric_limits<NodeId>::max()) {
            NodeId n = best;
            while (n != source) { attempted.push_back(poses.at(n)); n = parent.at(n); }
            attempted.push_back(route_start);
            std::reverse(attempted.begin(), attempted.end());
            if (autonomy::navigation::Distance(start, route_start) > 1e-9)
                attempted.insert(attempted.begin(), start);
            result.attempted = true;
            result.attempted_distance = best_remaining;
        }
        auto publish_attempt = [&]() {
            if (attempted.empty()) return;
            result.path.poses = std::move(attempted);
            for (std::size_t i = 1; i < result.path.poses.size(); ++i)
                result.length += autonomy::navigation::Distance(result.path.poses[i-1],
                                                                result.path.poses[i]);
            AINFO_EVERY(20) << "VISTA_ROUTE_ATTEMPTED nodes=" << result.path.poses.size()
                            << " remaining=" << result.attempted_distance;
        };
        if (options_.topology_filter) {
            // FAR has no grid fallback. The topology mode therefore reports only
            // the attempted approach when its contour graph cannot reach the goal.
            publish_attempt();
        } else {
            // Grid connectivity is a fallback, so graph sparsification cannot declare unreachable.
            // The fallback must expand from the admitted route origin: the raw pose can
            // be inside its own safety margin and would yield an empty field.
            autonomy::navigation::ReachabilityField field(
                std::make_shared<autonomy::navigation::GeometrySafety>(validator.safety()),
                route_start, 0, canceled);
            auto route = field.PathTo(route_goal);
            if (field.canceled() || is_canceled()) { result.canceled = true; return result; }
            if (!route.poses.empty()) {
                result.path = route; result.success = true;
                for (std::size_t i = 1; i < route.poses.size(); ++i)
                    result.length += autonomy::navigation::Distance(route.poses[i-1],route.poses[i]);
            } else {
                publish_attempt();
            }
        }
    }
    if (result.success && result.path.poses.size() >= 2) {
        std::lock_guard<std::mutex> momentum_lock(momentum_mutex_);
        recorded_path_ = result.path.poses;
        last_goal_ = result.goal_pose;
        last_start_ = start;
        momentum_counter_ = 0;
        // FAR trajectory_connects: the corridor the robot is about to follow
        // keeps its graph links admitted across the next map revision.
        dynamic_.RecordTraversal(result.path.poses);
    }
    // A 2D route is geometrically checked, but 3D/dynamic Safety still owns execution permission.
    result.execution_verified = false;
    return result;
}
}  // namespace autonomy::planning::planner::vista
