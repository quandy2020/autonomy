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
 * @file terrain_planner.cpp
 * @brief Local terrain occupancy and cylinder-constrained corridor search.
 */
#include "autonomy/planning/planner/far_planner/terrain_planner.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <queue>
#include <stdexcept>
#include <utility>

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
namespace {

/**
 * @brief Finite, strictly positive scalar used by lattice geometry.
 */
bool Positive(double value) { return std::isfinite(value) && value > 0.0; }

/**
 * @brief Map a world coordinate onto the coarse lattice, never clamping silently.
 */
int LatticeIndex(double world, double origin, double resolution) {
    return static_cast<int>(std::floor((world - origin) / resolution));
}

/**
 * @brief Distance from a point to the infinite chord, meters.
 */
double PerpendicularDistance(double px, double py, double ax, double ay,
                             double ux, double uy) {
    const double vx = px - ax;
    const double vy = py - ay;
    return std::abs(vx * uy - vy * ux);
}

}  // namespace

TerrainPlanner::TerrainPlanner(TerrainPlannerOptions options) : options_(options) {
    if (!Positive(options_.voxel_size) || !Positive(options_.local_range) ||
        !std::isfinite(options_.corridor_radius) || options_.corridor_radius < 0.0 ||
        options_.inflate_cells < 0 || !options_.maximum_expansions) {
        throw std::invalid_argument("invalid terrain planner limits");
    }
}

void TerrainPlanner::Clear() {
    has_evidence_ = false;
    width_ = 0;
    height_ = 0;
    cells_.clear();
    occupied_cells_ = 0;
}

void TerrainPlanner::Update(const perception::MapReadView& view, const Pose2d& center,
                            const autonomy::navigation::SafetyOptions& safety) {
    Clear();
    if (!options_.enabled) return;
    if (!view.grid || !std::isfinite(center.x) || !std::isfinite(center.y)) return;
    const bool volume_evidence = view.observed_volume &&
        view.observed_volume->voxels && !view.observed_volume->voxels->empty();
    has_evidence_ = view.has_height_evidence || volume_evidence;
    if (!has_evidence_) return;
    const auto& map = *view.grid;
    const double window = options_.local_range + options_.corridor_radius;
    center_x_ = center.x;
    center_y_ = center.y;
    origin_x_ = center.x - window;
    origin_y_ = center.y - window;
    const long double requested_width =
        std::ceil(static_cast<long double>(2.0 * window) / options_.voxel_size) + 1;
    if (!std::isfinite(static_cast<double>(requested_width)) ||
        requested_width > 100000 || requested_width <= 0) {
        throw std::length_error("terrain window exceeds the local lattice bound");
    }
    width_ = static_cast<int>(requested_width);
    height_ = width_;
    cells_.assign(static_cast<std::size_t>(width_) * height_, Cell{});
    const double minimum_gap = safety.robot_height + safety.vertical_margin;

    /*
     * One coarse cell covers several fine map cells. Any occupied or
     * height-limited fine cell blocks the coarse cell, so a thin wall cannot
     * vanish between coarse samples.
     */
    const int sub = std::max(1, static_cast<int>(std::ceil(options_.voxel_size / map.resolution())));
    for (int cy = 0; cy < height_; ++cy) {
        for (int cx = 0; cx < width_; ++cx) {
            Cell& cell = cells_[static_cast<std::size_t>(cy) * width_ + cx];
            bool measured = false;
            double maximum_floor = -std::numeric_limits<double>::infinity();
            double minimum_ceiling = std::numeric_limits<double>::infinity();
            for (int sy = 0; sy < sub; ++sy) {
                for (int sx = 0; sx < sub; ++sx) {
                    const double wx = origin_x_ + (cx + (sx + 0.5) / sub) * options_.voxel_size;
                    const double wy = origin_y_ + (cy + (sy + 0.5) / sub) * options_.voxel_size;
                    const auto index = map.WorldToCell({wx, wy, 0.0});
                    if (!index) continue;
                    const auto& fine = map.At(index->x, index->y);
                    measured = true;
                    if (fine.state == autonomy::navigation::CellState::kOccupied) {
                        cell.occupied = true;
                        continue;
                    }
                    maximum_floor = std::max(maximum_floor, fine.floor_height);
                    minimum_ceiling = std::min(minimum_ceiling, fine.ceiling_height);
                    if (std::isnan(fine.ceiling_height) ||
                        fine.ceiling_height - fine.floor_height < minimum_gap) {
                        cell.occupied = true;
                    }
                }
            }
            if (!measured) continue;
            if (maximum_floor > -std::numeric_limits<double>::infinity())
                cell.floor = maximum_floor;
            cell.ceiling = minimum_ceiling;
        }
    }

    /*
     * Sparse measured voxels only contribute where they intersect the
     * platform height band; a voxel far above the robot is not terrain.
     */
    if (volume_evidence) {
        const auto& volume = *view.observed_volume;
        if (Positive(volume.resolution)) {
            for (const auto& voxel : *volume.voxels) {
                if (voxel.state != perception::ObservedVoxelState::kOccupied) continue;
                const double wx = volume.origin.x() + (voxel.index.x() + 0.5) * volume.resolution;
                const double wy = volume.origin.y() + (voxel.index.y() + 0.5) * volume.resolution;
                const double low_z = volume.origin.z() + voxel.index.z() * volume.resolution;
                const auto map_index = map.WorldToCell({wx, wy, 0.0});
                double floor = 0.0;
                if (map_index) floor = map.At(map_index->x, map_index->y).floor_height;
                if (low_z > floor + minimum_gap) continue;
                if (low_z + volume.resolution < floor - safety.max_floor_step) continue;
                const int cx = LatticeIndex(wx, origin_x_, options_.voxel_size);
                const int cy = LatticeIndex(wy, origin_y_, options_.voxel_size);
                if (cx < 0 || cy < 0 || cx >= width_ || cy >= height_) continue;
                cells_[static_cast<std::size_t>(cy) * width_ + cx].occupied = true;
            }
        }
    }

    /*
     * FAR inflates terrain cells so a corridor cannot graze a measured edge.
     */
    if (options_.inflate_cells > 0 && !cells_.empty()) {
        std::vector<Cell> inflated = cells_;
        for (int cy = 0; cy < height_; ++cy) {
            for (int cx = 0; cx < width_; ++cx) {
                if (!cells_[static_cast<std::size_t>(cy) * width_ + cx].occupied) continue;
                for (int dy = -options_.inflate_cells; dy <= options_.inflate_cells; ++dy) {
                    for (int dx = -options_.inflate_cells; dx <= options_.inflate_cells; ++dx) {
                        const int nx = cx + dx;
                        const int ny = cy + dy;
                        if (nx < 0 || ny < 0 || nx >= width_ || ny >= height_) continue;
                        inflated[static_cast<std::size_t>(ny) * width_ + nx].occupied = true;
                    }
                }
            }
        }
        cells_.swap(inflated);
    }
    occupied_cells_ = static_cast<std::size_t>(std::count_if(
        cells_.begin(), cells_.end(), [](const Cell& cell) { return cell.occupied; }));
}

bool TerrainPlanner::IsPointOccupied(const Pose2d& point) const {
    if (cells_.empty()) return false;
    const int cx = LatticeIndex(point.x, origin_x_, options_.voxel_size);
    const int cy = LatticeIndex(point.y, origin_y_, options_.voxel_size);
    if (cx < 0 || cy < 0 || cx >= width_ || cy >= height_) return false;
    return cells_[static_cast<std::size_t>(cy) * width_ + cx].occupied;
}

double TerrainPlanner::VerticalClearance(const Pose2d& point) const {
    if (cells_.empty()) return std::numeric_limits<double>::infinity();
    const int cx = LatticeIndex(point.x, origin_x_, options_.voxel_size);
    const int cy = LatticeIndex(point.y, origin_y_, options_.voxel_size);
    if (cx < 0 || cy < 0 || cx >= width_ || cy >= height_)
        return std::numeric_limits<double>::infinity();
    const Cell& cell = cells_[static_cast<std::size_t>(cy) * width_ + cx];
    if (!std::isfinite(cell.ceiling)) return std::numeric_limits<double>::infinity();
    return cell.ceiling - cell.floor;
}

bool TerrainPlanner::SegmentFeasible(const Pose2d& from, const Pose2d& to) const {
    /*
     * Absent measured terrain, no edge can be rejected on terrain grounds.
     */
    if (!has_evidence_ || cells_.empty()) return true;
    const double dx = to.x - from.x;
    const double dy = to.y - from.y;
    const double length = std::hypot(dx, dy);
    if (length <= options_.voxel_size) return true;
    const double ux = dx / length;
    const double uy = dy / length;
    const int samples = static_cast<int>(std::ceil(length / (options_.voxel_size * 0.5)));
    bool chord_clear = true;
    for (int i = 0; i <= samples && chord_clear; ++i) {
        const double t = static_cast<double>(i) / samples;
        const double wx = from.x + dx * t;
        const double wy = from.y + dy * t;
        const int cx = LatticeIndex(wx, origin_x_, options_.voxel_size);
        const int cy = LatticeIndex(wy, origin_y_, options_.voxel_size);
        if (cx < 0 || cy < 0 || cx >= width_ || cy >= height_) {
            chord_clear = false;
            break;
        }
        if (cells_[static_cast<std::size_t>(cy) * width_ + cx].occupied &&
            i != samples) {
            chord_clear = false;
        }
    }
    if (chord_clear) return true;

    /*
     * The straight chord crossed terrain; FAR still admits the edge when a
     * terrain-feasible path exists inside the connection cylinder.
     */
    std::vector<Pose2d> path;
    return PlanPath(from, to, &path);
}

bool TerrainPlanner::PlanPath(const Pose2d& from, const Pose2d& to,
                              std::vector<Pose2d>* path) const {
    if (path) path->clear();
    if (!has_evidence_ || cells_.empty()) return true;
    const double dx = to.x - from.x;
    const double dy = to.y - from.y;
    const double length = std::hypot(dx, dy);
    if (length <= 1e-9) return true;
    const double ux = dx / length;
    const double uy = dy / length;
    const int start_x = LatticeIndex(from.x, origin_x_, options_.voxel_size);
    const int start_y = LatticeIndex(from.y, origin_y_, options_.voxel_size);
    const int goal_x = LatticeIndex(to.x, origin_x_, options_.voxel_size);
    const int goal_y = LatticeIndex(to.y, origin_y_, options_.voxel_size);
    auto inside = [&](int x, int y) {
        return x >= 0 && y >= 0 && x < width_ && y < height_;
    };
    if (!inside(start_x, start_y) || !inside(goal_x, goal_y)) return false;
    auto cell = [&](int x, int y) -> const Cell& {
        return cells_[static_cast<std::size_t>(y) * width_ + x];
    };
    if (cell(start_x, start_y).occupied) return false;

    /*
     * FAR admits an occupied goal cell; the goal itself is validated elsewhere.
     */
    auto in_cylinder = [&](int x, int y) {
        const double wx = origin_x_ + (x + 0.5) * options_.voxel_size;
        const double wy = origin_y_ + (y + 0.5) * options_.voxel_size;
        const double projection = (wx - from.x) * ux + (wy - from.y) * uy;
        if (projection < -options_.corridor_radius ||
            projection > length + options_.corridor_radius) {
            return false;
        }
        return PerpendicularDistance(wx, wy, from.x, from.y, ux, uy) <=
               options_.corridor_radius + 1e-9;
    };
    if (!in_cylinder(start_x, start_y) || !in_cylinder(goal_x, goal_y)) return false;
    const int count = width_ * height_;
    std::vector<double> gscore(static_cast<std::size_t>(count),
                               std::numeric_limits<double>::infinity());
    std::vector<int> parent(static_cast<std::size_t>(count), -1);
    std::vector<char> closed(static_cast<std::size_t>(count), 0);
    const int start_index = start_y * width_ + start_x;
    const int goal_index = goal_y * width_ + goal_x;
    auto heuristic = [&](int x, int y) {
        return std::hypot(static_cast<double>(x - goal_x), static_cast<double>(y - goal_y));
    };
    using Entry = std::pair<double, int>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
    gscore[start_index] = 0.0;
    open.push({heuristic(start_x, start_y), start_index});
    const int dxs[8] = {1, 1, 0, -1, -1, 0, 1, -1};
    const int dys[8] = {0, 1, 1, 0, 1, -1, -1, -1};
    std::size_t expansions = 0;
    bool found = false;
    while (!open.empty() && expansions < options_.maximum_expansions) {
        const auto [estimate, index] = open.top();
        open.pop();
        (void)estimate;
        if (closed[static_cast<std::size_t>(index)]) continue;
        closed[static_cast<std::size_t>(index)] = 1;
        ++expansions;
        if (index == goal_index) {
            found = true;
            break;
        }
        const int x = index % width_;
        const int y = index / width_;
        for (int k = 0; k < 8; ++k) {
            const int nx = x + dxs[k];
            const int ny = y + dys[k];
            if (!inside(nx, ny) || !in_cylinder(nx, ny)) continue;
            const int next = ny * width_ + nx;
            if (closed[static_cast<std::size_t>(next)]) continue;
            if (cell(nx, ny).occupied && next != goal_index) continue;

            /*
             * Diagonal moves may not squeeze between two blocked cells.
             */
            if (k >= 4 && (cell(x + dxs[k], y).occupied || cell(x, y + dys[k]).occupied))
                continue;
            const double step = (k >= 4) ? 1.4142135623730951 : 1.0;
            const double candidate = gscore[static_cast<std::size_t>(index)] + step;
            if (candidate + 1e-12 < gscore[static_cast<std::size_t>(next)]) {
                gscore[static_cast<std::size_t>(next)] = candidate;
                parent[static_cast<std::size_t>(next)] = index;
                open.push({candidate + heuristic(nx, ny), next});
            }
        }
    }
    if (!found || !path) return found;
    std::vector<Pose2d> reversed;
    for (int index = goal_index; index != -1; index = parent[static_cast<std::size_t>(index)]) {
        const int x = index % width_;
        const int y = index / width_;
        reversed.push_back({origin_x_ + (x + 0.5) * options_.voxel_size,
                            origin_y_ + (y + 0.5) * options_.voxel_size, 0.0});
        if (index == start_index) break;
    }
    if (reversed.empty() || (reversed.back().x != from.x && reversed.size() < 2))
        return false;
    std::reverse(reversed.begin(), reversed.end());
    path->push_back(from);
    for (std::size_t i = 1; i + 1 < reversed.size(); ++i) path->push_back(reversed[i]);
    path->push_back(to);
    return true;
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
