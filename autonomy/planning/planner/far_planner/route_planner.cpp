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
 * @file route_planner.cpp
 * @brief Map-contract admission and visibility routes without partial graph exposure.
 */
#include "autonomy/planning/planner/far_planner/route_planner.hpp"
#include "autonomy/planning/planner/far_planner/graph_planner.hpp"
#include "autonomy/planning/planner/far_planner/map_handler.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iterator>
#include <stdexcept>
#include <utility>

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
namespace {
/**
 * @brief Project scan voxels into the map lattice, including their XY extent.
 */
std::vector<std::size_t> ScanCells(const autonomy::navigation::GridMap& grid,
                                   const std::vector<Pose2d>& occupancy, double padding) {
    const auto span = [&](int limit) {
        return static_cast<int>(std::min<double>(limit, std::ceil(padding / grid.resolution())));
    };
    const int x_span = span(grid.width());
    const int y_span = span(grid.height());
    std::vector<std::size_t> cells;
    for (const auto& point : occupancy) {
        const auto center = grid.WorldToCell(point);
        if (!center) continue;
        const int x0 = center->x - std::min(center->x, x_span);
        const int x1 = center->x + std::min(grid.width() - 1 - center->x, x_span);
        const int y0 = center->y - std::min(center->y, y_span);
        const int y1 = center->y + std::min(grid.height() - 1 - center->y, y_span);
        for (int y = y0; y <= y1; ++y) {
            for (int x = x0; x <= x1; ++x) {
                if (grid.At(x, y).state == autonomy::navigation::CellState::kOccupied) continue;
                const auto cell = grid.CellCenter(x, y);
                const double half = grid.resolution() * .5;
                const double dx = std::max(0.0, std::abs(cell.x - point.x) - half);
                const double dy = std::max(0.0, std::abs(cell.y - point.y) - half);
                if (std::hypot(dx, dy) <= padding) cells.push_back(grid.Index(x, y));
            }
        }
    }
    std::sort(cells.begin(), cells.end());
    cells.erase(std::unique(cells.begin(), cells.end()), cells.end());
    return cells;
}
/**
 * @brief Reject malformed views before replacing any accepted graph geometry.
 */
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

/**
 * @brief Assemble the canonical option set from the compatibility arguments.
 */
FarRoutePlannerOptions MakeOptions(autonomy::navigation::SafetyOptions safety,
                                     std::size_t maximum_nodes,
                                     unsigned edge_confirmation_votes,
                                     double goal_adjust_radius,
                                     double momentum_distance,
                                     unsigned momentum_threshold,
                                     DynamicGraphOptions dynamic,
                                     TerrainPlannerOptions terrain) {
    FarRoutePlannerOptions options;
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

FarRoutePlanner::FarRoutePlanner(FarRoutePlannerOptions options)
    : options_(std::move(options)),
      dynamic_(options_.dynamic),
      terrain_(options_.terrain),
      scan_handler_(options_.scan),
      updater_({options_.maximum_nodes, kDefaultMaximumEdgeLength,
                options_.edge_confirmation_votes,
                options_.topology_filter
                    ? kDefaultMergeMargin
                    : options_.safety.robot_radius + options_.safety.horizontal_margin,
                options_.topology_filter ? kFarParityFanout : options_.maximum_connections,
                options_.surface, options_.topology_filter,
                options_.use_image_contours, options_.scan.terrain_range}) {
    options_.goal_adjust_radius = std::max(0.0, options_.goal_adjust_radius);
    options_.momentum_distance = std::max(0.0, options_.momentum_distance);
    options_.surface.leaf_size = kDefaultLeafSize;
    options_.surface.angle_noise = kDefaultAngleNoise;
    options_.surface.nav_clear_distance =
        options_.safety.robot_radius + kDefaultLeafSize;

    /*
     * FAR MarginAngleNoise uses kNearDist = robot_dim, not the dynamic-graph
     * near-set radius. Using the larger value widened every wedge.
     */
    options_.surface.near_distance = 2.0 * options_.safety.robot_radius;
    updater_.SetSurfaceOptions(options_.surface);
    updater_.SetDynamicGraph(&dynamic_);
    updater_.SetTerrainPlanner(&terrain_);
    graph_planner_ = std::make_unique<GraphPlanner>();
    graph_ = std::make_shared<VisibilityGraph>();
}

void FarRoutePlanner::EnsureWritableGraph() {
    if (!graph_ || graph_.use_count() > 1) {
        graph_ = std::make_shared<VisibilityGraph>(
            graph_ ? *graph_ : VisibilityGraph{});
    }
}

bool FarRoutePlanner::StartObservation(autolink::Node* node) {
    return scan_handler_.Start(node);
}

FarRoutePlanner::~FarRoutePlanner() = default;

FarRoutePlanner::FarRoutePlanner(autonomy::navigation::SafetyOptions safety,
                                     std::size_t maximum_nodes,
                                     unsigned edge_confirmation_votes,
                                     double goal_adjust_radius,
                                     double momentum_distance,
                                     unsigned momentum_threshold,
                                     DynamicGraphOptions dynamic,
                                     TerrainPlannerOptions terrain)
    : FarRoutePlanner(MakeOptions(std::move(safety), maximum_nodes,
                                    edge_confirmation_votes, goal_adjust_radius,
                                    momentum_distance, momentum_threshold,
                                    std::move(dynamic), std::move(terrain))) {}

GraphUpdateStats FarRoutePlanner::Update(const perception::MapReadView& map) {
    Pose2d center{map.grid ? map.grid->origin_x() + map.grid->width() * map.grid->resolution() * 0.5
                           : 0.0,
                  map.grid ? map.grid->origin_y() + map.grid->height() * map.grid->resolution() * 0.5
                           : 0.0,
                  0.0};
    return UpdateMap(map, center, std::nullopt);
}
GraphUpdateStats FarRoutePlanner::Update(const perception::MapReadView& map,
                                           const Pose2d& robot) {
    return UpdateMap(map, robot, robot);
}
GraphUpdateStats FarRoutePlanner::UpdateMap(const perception::MapReadView& map,
                                              const Pose2d& center,
                                              const std::optional<Pose2d>& topology_robot) {
    const auto started = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(mutex_);
    if (map_ && (map.map_epoch < map_->map_epoch ||
        (map.map_epoch == map_->map_epoch &&
         map.geometry_revision < map_->geometry_revision))) return {};
    ValidateView(map, map_);
    if (!autonomy::navigation::IsFinite(center))
        throw std::invalid_argument("visibility update needs a finite robot pose");
    EnsureWritableGraph();
    if (options_.topology_filter && map.grid) {
        /*
         * FAR Utility defaults for the reference run: kNavClearDist =
         * robot_dim / 2 + voxel, kLeafSize = voxel, kAngleNoise = 15 deg.
         */
        const double resolution = map.grid->resolution();
        options_.surface.nav_clear_distance = options_.safety.robot_radius + resolution;
        options_.surface.leaf_size = resolution;
        options_.surface.angle_noise = 15.0 * 3.14159265358979323846 / 180.0;
        options_.surface.near_distance = 2.0 * options_.safety.robot_radius;
        updater_.SetSurfaceOptions(options_.surface);
    }
    if (!map_ || map.map_epoch != map_->map_epoch) {
        graph_planner_->ClearGoalVotes();
        dynamic_.ClearTraversal();
        scan_center_.reset();
    }
    scan_handler_.SetMapFrame(map.frame_id, map.map_epoch);
    if (topology_robot) scan_center_ = topology_robot;
    const auto scan_center = scan_center_.value_or(center);
    dynamic_.SetRobotPose(scan_center);
    scan_handler_.SetRobotPose(scan_center.x, scan_center.y, 0.0, scan_center.yaw);

    /*
     * Terrain evidence is local: the same snapshot still yields a different
     * corridor window when the robot moves, so the update is repeated here.
     */
    terrain_.Update(map, scan_center, options_.safety);

    /*
     * Stage allocating view ownership and safety construction before graph mutation.
     */
    auto pending = map;
    const double scan_padding = options_.scan.voxel_size / std::sqrt(2.0) +
        (map.footprint_inflated
             ? options_.safety.robot_radius + options_.safety.horizontal_margin : 0.0);
    const auto scan = scan_handler_.PlanarOccupied();
    auto scan_cells = ScanCells(*map.grid, scan.occupied, scan_padding);
    const bool scan_changed = scan_cells != scan_cells_;
    if (!scan_cells.empty() && !scan_changed && source_grid_ == map.grid && map_) {
        pending.grid = map_->grid;
    } else if (!scan_cells.empty()) {
        auto overlay = std::make_shared<autonomy::navigation::GridMap>(*map.grid);
        for (const auto index : scan_cells) {
            const auto cell = overlay->FromIndex(index);
            auto occupied = overlay->At(cell.x, cell.y);
            occupied.state = autonomy::navigation::CellState::kOccupied;
            overlay->Set(cell.x, cell.y, occupied);
        }
        pending.grid = std::move(overlay);
    }
    auto safety = options_.safety;
    if (options_.topology_filter) {
        /*
         * FAR boundary contours plan through unmapped space; the command gate
         * still certifies real motion.
         */
        safety.allow_unknown = true;
    }
    const bool same_epoch = map_ && map.map_epoch == map_->map_epoch;
    const bool geometry_changed = !same_epoch || map.geometry_revision != map_->geometry_revision;
    const bool changed_extent = map_ &&
        (map_->grid->origin_x() != map.grid->origin_x() ||
         map_->grid->origin_y() != map.grid->origin_y() ||
         map_->grid->width() != map.grid->width() || map_->grid->height() != map.grid->height());
    const bool projection_changed =
        options_.topology_filter && scan_cells.empty() != scan_cells_.empty();
    const bool full = !ready_ || changed_extent || !same_epoch || projection_changed ||
        (geometry_changed && map.dirty_regions.empty()) ||
        (scan_changed && options_.use_image_contours);
    if (!geometry_changed) pending.dirty_regions.clear();
    if (scan_changed && !full) {
        std::vector<std::size_t> changed;
        std::set_symmetric_difference(scan_cells_.begin(), scan_cells_.end(),
                                      scan_cells.begin(), scan_cells.end(),
                                      std::back_inserter(changed));
        const auto& grid = *map.grid;
        const double half = grid.resolution() * .5;
        const auto first = grid.FromIndex(changed.front());
        const auto first_center = grid.CellCenter(first.x, first.y);
        Bounds2d bounds{first_center.x - half, first_center.y - half,
                        first_center.x + half, first_center.y + half};
        for (const auto index : changed) {
            const auto cell = grid.FromIndex(index);
            const auto point = grid.CellCenter(cell.x, cell.y);
            bounds.min_x = std::min(bounds.min_x, point.x - half);
            bounds.min_y = std::min(bounds.min_y, point.y - half);
            bounds.max_x = std::max(bounds.max_x, point.x + half);
            bounds.max_y = std::max(bounds.max_y, point.y + half);
        }
        pending.dirty_regions.push_back(bounds);
    }
    try {
        auto validator = validator_;
        if (!ready_ || geometry_changed || !validator || pending.grid != map_->grid ||
            pending.startup_support || map_->startup_support) {
            validator = std::make_shared<EdgeValidator>(pending, safety);
        }
        auto stats = updater_.Update(pending, *validator, *graph_, full, scan_center_,
                                     scan_changed, !scan_cells.empty(),
                                     scan.sample_revision != scan_sample_revision_);
        MapHandler::AdjustNodesHeight(map, options_.safety.robot_height, graph_.get());
        if (geometry_changed || scan_changed) {
            graph_planner_->ClearMomentum();
        }
        source_grid_ = map.grid;
        scan_cells_ = std::move(scan_cells);
        scan_sample_revision_ = scan.sample_revision;
        validator_ = std::move(validator);
        map_ = std::move(pending);
        ready_ = true;
        const double elapsed_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - started).count();
        ++metrics_.updates;
        metrics_.last_update_ms = elapsed_ms;
        metrics_.total_update_ms += elapsed_ms;
        metrics_.nodes = graph_->nodes.size();
        metrics_.edges = graph_->edges.size();
        metrics_.covered_nodes = stats.covered_nodes;
        return stats;
    } catch (...) {
        /*
         * Retain only the admission contract, never route over a partial graph
         * or authorize old free space after receiving a newer blocked snapshot.
         */
        graph_ = std::make_shared<VisibilityGraph>();
        validator_.reset();
        updater_.Clear();
        terrain_.Clear();
        ready_ = false;
        throw;
    }
}
void FarRoutePlanner::SetAllowUnknown(bool allow) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (options_.safety.allow_unknown == allow) return;
    options_.safety.allow_unknown = allow;
    ready_ = false;
    graph_planner_->ClearMomentum();
    graph_planner_->ClearGoalVotes();
}
bool FarRoutePlanner::RecordTraversal(std::uint64_t map_epoch, const std::vector<Pose2d>& path) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!ready_ || !map_ || map_->map_epoch != map_epoch ||
        std::any_of(path.begin(), path.end(), [](const auto& pose) {
            return !autonomy::navigation::IsFinite(pose);
        })) return false;
    dynamic_.RecordTraversal(path);
    return true;
}
VisibilityGraph FarRoutePlanner::GraphSnapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return graph_ ? *graph_ : VisibilityGraph{};
}
std::shared_ptr<const VisibilityGraph> FarRoutePlanner::SharedGraph() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return ready_ ? graph_ : nullptr;
}
std::optional<FarMapEvidence> FarRoutePlanner::Evidence() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!ready_ || !map_ || !graph_) return {};
    return MakeMapEvidence(*graph_, map_->frame_id);
}

FarPlannerMetrics FarRoutePlanner::Metrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return metrics_;
}

FarRoute FarRoutePlanner::CreateRoute(const Pose2d& start, const Pose2d& goal,
                                         const std::function<bool()>& canceled) const {
    const auto started = std::chrono::steady_clock::now();
    std::optional<perception::MapReadView> map;
    std::shared_ptr<const VisibilityGraph> graph;
    std::shared_ptr<const EdgeValidator> validator;
    FarRoutePlannerOptions options;
    bool has_scan_overlay = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (ready_ && graph_) {
            map = map_;
            graph = graph_;
            validator = validator_;
            options = options_;
            has_scan_overlay = !scan_cells_.empty();
        }
    }
    FarRoute result;
    if (!map || !graph || !validator || !autonomy::navigation::IsFinite(start) ||
        !autonomy::navigation::IsFinite(goal)) {
        std::lock_guard<std::mutex> lock(mutex_);
        ++metrics_.queries;
        metrics_.last_query_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - started).count();
        metrics_.total_query_ms += metrics_.last_query_ms;
        return result;
    }
    result = graph_planner_->PathToGoal(*graph, *map, validator, options, start, goal, canceled,
                                      has_scan_overlay);
    std::lock_guard<std::mutex> lock(mutex_);
    if (!ready_ || graph_->observation_revision != graph->observation_revision ||
        options.safety.allow_unknown != options_.safety.allow_unknown) {
        result = {};
        result.canceled = true;
    }
    ++metrics_.queries;
    metrics_.last_query_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - started).count();
    metrics_.total_query_ms += metrics_.last_query_ms;
    return result;
}
}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
