/*
 * Copyright 2026 Autodriver contributors duyongquan (quandy2020@126.com)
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
 * @file map_connector.cpp
 * @brief Occupancy-grid connectivity implementation.
 */

#include "autonomy/task/navigation/coverage/map_connector.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <iterator>
#include <limits>
#include <memory>
#include <queue>
#include <unordered_map>

#include "autonomy/common/math/grid_traversal.hpp"

namespace autonomy::task::coverage {
namespace {

constexpr double kInfinity = std::numeric_limits<double>::max() / 4.0;

/**
 * @brief Eight-connected neighbourhood used for metric grid searches.
 */
constexpr int kSteps[8][2] = {{1, 0}, {-1, 0}, {0, 1},  {0, -1},
                              {1, 1}, {1, -1}, {-1, 1}, {-1, -1}};

constexpr int kTileSide = 32;

int TileOffset(int column, int row) {
  return (row % kTileSide) * kTileSide + column % kTileSide;
}

}  // namespace

struct MapConnector::SearchWorkspace::Tile {
  std::array<double, kTileSide * kTileSide> cost;
  // Only a relaxation from a finite cost makes a parent readable.
  std::array<std::uint8_t, kTileSide * kTileSide> parent;
};

MapConnector::SearchWorkspace::SearchWorkspace() = default;
MapConnector::SearchWorkspace::~SearchWorkspace() = default;

void MapConnector::SearchWorkspace::Reset(int width, int height) {
  columns_ = 1 + (width - 1) / kTileSide;
  tiles_.assign(columns_ * (1 + (height - 1) / kTileSide), nullptr);
  used_ = 0;
  frontier_.clear();
}

MapConnector::SearchWorkspace::Tile& MapConnector::SearchWorkspace::At(
    int column, int row) {
  auto& tile = tiles_[(row / kTileSide) * columns_ + column / kTileSide];
  if (!tile) {
    if (used_ == pool_.size()) pool_.push_back(std::make_unique<Tile>());
    tile = pool_[used_++].get();
    tile->cost.fill(kInfinity);
  }
  return *tile;
}

MapConnector::MapConnector(const proto::OccupancyMap& map,
                           const Options& options) {
  width_ = static_cast<int>(map.width());
  height_ = static_cast<int>(map.height());
  resolution_ = map.resolution();
  origin_x_ = map.origin_x();
  origin_y_ = map.origin_y();
  origin_cos_ = std::cos(map.origin_yaw());
  origin_sin_ = std::sin(map.origin_yaw());
  if (width_ <= 0 || height_ <= 0 || !std::isfinite(resolution_) ||
      resolution_ <= 0.0 || !std::isfinite(origin_x_) ||
      !std::isfinite(origin_y_) || !std::isfinite(map.origin_yaw()) ||
      map.data_size() / width_ < height_) {
    width_ = 0;
    height_ = 0;
    return;
  }
  free_.assign(static_cast<std::size_t>(width_ * height_), 1);
  for (int row = 0; row < height_; ++row) {
    for (int column = 0; column < width_; ++column) {
      // Occupancy grids run bottom-up in row-major order.
      const int value = map.data(row * width_ + column);
      const bool free = value >= 0 && value < options.occupied_threshold;
      free_[static_cast<std::size_t>(row * width_ + column)] =
          free ? 1 : 0;
    }
  }
  Inflate(options.clearance);
}

bool MapConnector::CellFree(int column, int row) const {
  if (column < 0 || row < 0 || column >= width_ || row >= height_) {
    return false;
  }
  return free_[static_cast<std::size_t>(row * width_ + column)] != 0;
}

bool MapConnector::StepFree(int column, int row, int next_column,
                            int next_row) const {
  return ::autonomy::common::math::GridStepFree(
      column, row, next_column, next_row,
      [this](int x, int y) { return CellFree(x, y); });
}

std::pair<double, double> MapConnector::GridPoint(double x, double y) const {
  const double dx = x - origin_x_;
  const double dy = y - origin_y_;
  const double local_x = origin_cos_ * dx + origin_sin_ * dy;
  const double local_y = -origin_sin_ * dx + origin_cos_ * dy;
  return {local_x / resolution_, local_y / resolution_};
}

std::pair<int, int> MapConnector::Cell(double x, double y) const {
  const auto [column, row] = GridPoint(x, y);
  return {static_cast<int>(std::floor(column)), static_cast<int>(std::floor(row))};
}

std::pair<double, double> MapConnector::World(int column, int row) const {
  const double local_x = (static_cast<double>(column) + 0.5) * resolution_;
  const double local_y = (static_cast<double>(row) + 0.5) * resolution_;
  return {origin_x_ + origin_cos_ * local_x - origin_sin_ * local_y,
          origin_y_ + origin_sin_ * local_x + origin_cos_ * local_y};
}

bool MapConnector::Free(double x, double y) const {
  const auto cell = Cell(x, y);
  return CellFree(cell.first, cell.second);
}

bool MapConnector::SegmentFree(const std::pair<double, double>& from,
                               const std::pair<double, double>& to) const {
  if (!Valid()) {
    return false;
  }
  return GridSegmentFree(GridPoint(from.first, from.second),
                         GridPoint(to.first, to.second));
}

std::optional<int> MapConnector::FirstBlockedPose(
    const NavPath& path, const CancelChecker& cancel) const {
  if (path.poses_size() == 0) return std::nullopt;
  if (!Valid()) return 0;
  std::pair<double, double> previous;
  for (int i = 0; i < path.poses_size(); ++i) {
    if (i % 256 == 0) CheckCanceled(cancel);
    const auto& point = path.poses(i).pose().position();
    const auto current = GridPoint(point.x(), point.y());
    if (!GridSegmentFree(i == 0 ? current : previous, current)) return i;
    previous = current;
  }
  return std::nullopt;
}

bool MapConnector::GridSegmentFree(const std::pair<double, double>& from,
                                   const std::pair<double, double>& to) const {
  return ::autonomy::common::math::GridSegmentFree(
      from, to, width_, height_,
      [this](int x, int y) { return CellFree(x, y); });
}

void MapConnector::Inflate(double clearance) {
  if (clearance <= 0.0 || free_.empty()) {
    return;
  }
  if (clearance < resolution_) return;
  std::queue<int> frontier;
  for (std::size_t index = 0; index < free_.size(); ++index) {
    if (!free_[index]) frontier.push(static_cast<int>(index));
  }
  // Eight-connected BFS advances exactly one raster layer per iteration.
  // Mark on enqueue so free_ doubles as the visited mask.
  for (std::size_t layer = 1;
       !frontier.empty() && layer * resolution_ <= clearance; ++layer) {
    const bool expand_next = (layer + 1) * resolution_ <= clearance;
    for (std::size_t remaining = frontier.size(); remaining > 0; --remaining) {
      const int index = frontier.front();
      frontier.pop();
      const int row = index / width_;
      const int column = index % width_;
      for (const auto& step : kSteps) {
        const int x = column + step[0];
        const int y = row + step[1];
        if (!CellFree(x, y)) continue;
        const int next = y * width_ + x;
        free_[next] = 0;
        if (expand_next) frontier.push(next);
      }
    }
  }
}

std::pair<double, double> MapConnector::NearestFree(
    const std::pair<double, double>& point) const {
  if (!Valid() || Free(point.first, point.second)) {
    return point;
  }
  const auto start = Cell(point.first, point.second);
  const int limit = std::max(width_, height_);
  // Visit only the new perimeter, in the same row-major tie order as
  // the square scan. Interior cells were already tested at smaller radii.
  for (int radius = 1; radius <= limit; ++radius) {
    for (int dy = -radius; dy <= radius; ++dy) {
      const int row = start.second + dy;
      if (row < 0 || row >= height_) continue;
      if (dy == -radius || dy == radius) {
        const int left = std::max(0, start.first - radius);
        const int right = std::min(width_ - 1, start.first + radius);
        for (int column = left; column <= right; ++column) {
          if (CellFree(column, row)) return World(column, row);
        }
      } else {
        for (int column : {start.first - radius, start.first + radius}) {
          if (CellFree(column, row)) return World(column, row);
        }
      }
    }
  }
  return point;
}

MapConnector::Visit MapConnector::Connect(const std::pair<double, double>& from,
                                          const std::pair<double, double>& to,
                                          const CancelChecker& cancel) const {
  SearchWorkspace workspace;
  return Connect(from, to, workspace, cancel);
}

MapConnector::Visit MapConnector::Connect(const std::pair<double, double>& from,
                                          const std::pair<double, double>& to,
                                          SearchWorkspace& workspace,
                                          const CancelChecker& cancel) const {
  CheckCanceled(cancel);
  Visit visit;
  if (!Valid()) {
    return visit;
  }
  const auto snapped_from = NearestFree(from);
  const auto snapped_to = NearestFree(to);
  const auto start = Cell(snapped_from.first, snapped_from.second);
  const auto goal = Cell(snapped_to.first, snapped_to.second);
  if (!CellFree(start.first, start.second) ||
      !CellFree(goal.first, goal.second)) {
    return visit;
  }
  // Octile distance is a lower bound for this eight-connected raster.
  const double diagonal = resolution_ * std::sqrt(2.0);
  const auto estimate = [&](int column, int row) {
    const int dx = std::abs(column - goal.first);
    const int dy = std::abs(row - goal.second);
    return resolution_ * std::abs(dx - dy) + diagonal * std::min(dx, dy);
  };
  workspace.Reset(width_, height_);
  workspace.At(start.first, start.second)
      .cost[TileOffset(start.first, start.second)] = 0.0;
  // Keep the priority queue's backing storage between links. The index
  // remains the secondary key for deterministic equal-cost expansion.
  auto& frontier = workspace.frontier_;
  const auto push = [&](double priority, int index) {
    frontier.emplace_back(priority, index);
    std::push_heap(frontier.begin(), frontier.end(), std::greater<>{});
  };
  push(estimate(start.first, start.second),
       start.second * width_ + start.first);
  std::size_t popped = 0;
  while (!frontier.empty()) {
    if (++popped % 1024 == 0) CheckCanceled(cancel);
    std::pop_heap(frontier.begin(), frontier.end(), std::greater<>{});
    const auto [priority, index] = frontier.back();
    frontier.pop_back();
    const int row = index / width_;
    const int column = index % width_;
    const double cost = workspace.At(column, row).cost[TileOffset(column, row)];
    if (priority > cost + estimate(column, row) + 1e-12) continue;
    if (column == goal.first && row == goal.second) break;
    for (std::uint8_t direction = 0; direction < std::size(kSteps);
         ++direction) {
      const auto& step = kSteps[direction];
      const int x = column + step[0];
      const int y = row + step[1];
      if (!StepFree(column, row, x, y)) continue;
      auto& tile = workspace.At(x, y);
      const int offset = TileOffset(x, y);
      const double candidate =
          cost + (step[0] && step[1] ? diagonal : resolution_);
      if (candidate + 1e-12 < tile.cost[offset]) {
        tile.cost[offset] = candidate;
        tile.parent[offset] = direction;
        push(candidate + estimate(x, y), y * width_ + x);
      }
    }
  }
  int x = goal.first;
  int y = goal.second;
  if (workspace.At(x, y).cost[TileOffset(x, y)] >= kInfinity) return visit;

  // Trace directly into the result in reverse order, retaining only bends
  // and the grid centres needed to connect off-centre endpoints safely.
  visit.points.push_back(snapped_to);
  if (start != goal) {
    const auto end_center = World(x, y);
    if (snapped_to != end_center) visit.points.push_back(end_center);
    int previous = -1;
    while (x != start.first || y != start.second) {
      const int direction = workspace.At(x, y).parent[TileOffset(x, y)];
      if (previous >= 0 && previous != direction)
        visit.points.push_back(World(x, y));
      previous = direction;
      x -= kSteps[direction][0];
      y -= kSteps[direction][1];
    }
    const auto start_center = World(x, y);
    if (snapped_from != start_center) visit.points.push_back(start_center);
  }
  visit.points.push_back(snapped_from);
  std::reverse(visit.points.begin(), visit.points.end());
  for (std::size_t index = 1; index < visit.points.size(); ++index) {
    visit.distance +=
        std::hypot(visit.points[index].first - visit.points[index - 1].first,
                   visit.points[index].second - visit.points[index - 1].second);
  }
  return visit;
}

std::vector<double> MapConnector::Distances(
    const std::pair<double, double>& from,
    const std::vector<std::pair<double, double>>& targets,
    std::vector<double>* workspace, const CancelChecker& cancel) const {
  CheckCanceled(cancel);
  if (targets.empty()) return {};
  std::vector<double> result(targets.size(), kInfinity);
  if (!Valid()) {
    for (std::size_t i = 0; i < targets.size(); ++i) {
      result[i] = std::hypot(targets[i].first - from.first,
                             targets[i].second - from.second);
    }
    return result;
  }
  const auto snapped_from = NearestFree(from);
  const auto start = Cell(snapped_from.first, snapped_from.second);
  if (!CellFree(start.first, start.second)) {
    return result;
  }
  const std::size_t total = free_.size();
  std::unordered_multimap<std::size_t, std::size_t> wanted;
  wanted.reserve(targets.size());
  for (std::size_t i = 0; i < targets.size(); ++i) {
    const auto snapped = NearestFree(targets[i]);
    const auto cell = Cell(snapped.first, snapped.second);
    if (!CellFree(cell.first, cell.second)) {
      continue;
    }
    wanted.emplace(static_cast<std::size_t>(cell.second * width_ + cell.first), i);
  }
  if (wanted.empty()) return result;
  std::vector<double> local;
  auto& best = workspace ? *workspace : local;
  best.assign(total, kInfinity);
  const std::size_t start_index =
      static_cast<std::size_t>(start.second * width_ + start.first);
  best[start_index] = 0.0;
  using Entry = std::pair<double, std::size_t>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
  queue.emplace(0.0, start_index);
  std::size_t remaining = wanted.size();
  std::size_t popped = 0;
  while (!queue.empty() && remaining > 0) {
    if (++popped % 1024 == 0) CheckCanceled(cancel);
    const auto [cost, index] = queue.top();
    queue.pop();
    if (cost > best[index] + 1e-12) {
      continue;
    }
    const auto [first, last] = wanted.equal_range(index);
    for (auto hit = first; hit != last; ++hit) {
      result[hit->second] = cost;
      --remaining;
    }
    if (remaining == 0) break;
    const int row = static_cast<int>(index) / width_;
    const int column = static_cast<int>(index) % width_;
    for (const auto& step : kSteps) {
      const int next_column = column + step[0];
      const int next_row = row + step[1];
      if (!StepFree(column, row, next_column, next_row)) {
        continue;
      }
      const auto next =
          static_cast<std::size_t>(next_row * width_ + next_column);
      const bool diagonal = step[0] != 0 && step[1] != 0;
      const double candidate =
          cost + (diagonal ? resolution_ * std::sqrt(2.0) : resolution_);
      if (candidate + 1e-12 < best[next]) {
        best[next] = candidate;
        queue.emplace(candidate, next);
      }
    }
  }
  return result;
}

double MapConnector::Distance(const std::pair<double, double>& from,
                              const std::pair<double, double>& to) const {
  const double direct = std::hypot(to.first - from.first, to.second - from.second);
  if (!Valid()) {
    return direct;
  }
  const auto visit = Connect(from, to);
  return visit.points.empty() ? kInfinity : visit.distance;
}

}  // namespace autonomy::task::coverage
