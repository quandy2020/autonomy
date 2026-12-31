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
#include <cstdint>
#include <memory>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <limits>
#include <queue>
#include <unordered_map>

namespace autonomy::task::coverage {
namespace {

constexpr double kInfinity = std::numeric_limits<double>::max() / 4.0;

/**
 * @brief Eight-connected neighbourhood used for metric grid searches.
 */
constexpr int kSteps[8][2] = {{1, 0},  {-1, 0}, {0, 1},  {0, -1},
                              {1, 1},  {1, -1}, {-1, 1}, {-1, -1}};

/// Sparse, query-local search state. Only tiles touched by A* own cells.
class SearchTiles {
 public:
  static constexpr int kSide = 32;
  struct Tile {
    std::array<double, kSide * kSide> cost;
    // Incoming step index. Only read for successfully relaxed cells.
    std::array<std::uint8_t, kSide * kSide> parent;
    Tile() { cost.fill(kInfinity); }
  };

  SearchTiles(int width, int height)
      : columns_(1 + (width - 1) / kSide),
        tiles_(columns_ * (1 + (height - 1) / kSide)) {}

  /// Coordinates must already have passed the raster bounds check.
  Tile& At(int column, int row) {
    auto& tile = tiles_[(row / kSide) * columns_ + column / kSide];
    if (!tile) tile = std::make_unique<Tile>();
    return *tile;
  }

  static int Offset(int column, int row) {
    return (row % kSide) * kSide + column % kSide;
  }

 private:
  int columns_;
  std::vector<std::unique_ptr<Tile>> tiles_;
};

}  // namespace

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
  return CellFree(next_column, next_row) &&
         (column == next_column || row == next_row ||
          (CellFree(next_column, row) && CellFree(column, next_row)));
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
  const auto [x, y] = GridPoint(from.first, from.second);
  const auto [end_x, end_y] = GridPoint(to.first, to.second);
  const auto inside = [this](double u, double v) {
    return u >= 0.0 && v >= 0.0 && u < width_ && v < height_;
  };
  if (!inside(x, y) || !inside(end_x, end_y)) {
    return false;
  }
  int column = static_cast<int>(x);
  int row = static_cast<int>(y);
  const int goal_column = static_cast<int>(end_x);
  const int goal_row = static_cast<int>(end_y);
  if (!CellFree(column, row)) {
    return false;
  }
  const int dx = end_x > x ? 1 : -1;
  const int dy = end_y > y ? 1 : -1;
  // Compare crossing parameters by cross multiplication. Once one axis
  // reaches its goal cell, only the other axis may advance.
  while (column != goal_column || row != goal_row) {
    const double tx = std::abs(column + (dx > 0) - x) * std::abs(end_y - y);
    const double ty = std::abs(row + (dy > 0) - y) * std::abs(end_x - x);
    const bool move_x = column != goal_column &&
                        (row == goal_row || tx <= ty + 1e-12);
    const bool move_y = row != goal_row &&
                        (column == goal_column || ty <= tx + 1e-12);
    const int next_column = move_x ? column + dx : column;
    const int next_row = move_y ? row + dy : row;
    if (!StepFree(column, row, next_column, next_row)) {
      return false;
    }
    column = next_column;
    row = next_row;
  }
  return true;
}

void MapConnector::Inflate(double clearance) {
  if (clearance <= 0.0 || free_.empty()) {
    return;
  }
  const int radius = static_cast<int>(std::ceil(clearance / resolution_));
  if (radius <= 0) {
    return;
  }
  std::vector<int> distance(free_.size(), radius + 1);
  std::queue<int> frontier;
  for (std::size_t index = 0; index < free_.size(); ++index) {
    if (free_[index] == 0) {
      distance[index] = 0;
      frontier.push(static_cast<int>(index));
    }
  }
  while (!frontier.empty()) {
    const int index = frontier.front();
    frontier.pop();
    const int row = index / width_;
    const int column = index % width_;
    for (const auto& step : kSteps) {
      const int next_column = column + step[0];
      const int next_row = row + step[1];
      if (next_column < 0 || next_row < 0 || next_column >= width_ ||
          next_row >= height_) {
        continue;
      }
      const int next = next_row * width_ + next_column;
      if (distance[next] > distance[index] + 1) {
        distance[next] = distance[index] + 1;
        frontier.push(next);
      }
    }
  }
  for (std::size_t index = 0; index < free_.size(); ++index) {
    if (static_cast<double>(distance[index]) * resolution_ <= clearance) {
      free_[index] = 0;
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

MapConnector::Visit MapConnector::Connect(
    const std::pair<double, double>& from,
    const std::pair<double, double>& to, const CancelChecker& cancel) const {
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
  SearchTiles tiles(width_, height_);
  tiles.At(start.first, start.second).cost[SearchTiles::Offset(start.first, start.second)] = 0.0;
  using Entry = std::pair<double, int>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
  queue.emplace(estimate(start.first, start.second), start.second * width_ + start.first);
  std::size_t popped = 0;
  while (!queue.empty()) {
    if (++popped % 1024 == 0) CheckCanceled(cancel);
    const auto [priority, index] = queue.top();
    queue.pop();
    const int row = index / width_;
    const int column = index % width_;
    const double cost = tiles.At(column, row).cost[SearchTiles::Offset(column, row)];
    if (priority > cost + estimate(column, row) + 1e-12) continue;
    if (column == goal.first && row == goal.second) break;
    for (std::uint8_t direction = 0; direction < std::size(kSteps); ++direction) {
      const auto& step = kSteps[direction];
      const int x = column + step[0];
      const int y = row + step[1];
      if (!StepFree(column, row, x, y)) continue;
      auto& tile = tiles.At(x, y);
      const int offset = SearchTiles::Offset(x, y);
      const double candidate = cost + (step[0] && step[1] ? diagonal : resolution_);
      if (candidate + 1e-12 < tile.cost[offset]) {
        tile.cost[offset] = candidate;
        tile.parent[offset] = direction;
        queue.emplace(candidate + estimate(x, y), y * width_ + x);
      }
    }
  }
  int x = goal.first;
  int y = goal.second;
  if (tiles.At(x, y).cost[SearchTiles::Offset(x, y)] >= kInfinity) return visit;

  // Trace directly into the result in reverse order, retaining only bends
  // and the grid centres needed to connect off-centre endpoints safely.
  visit.points.push_back(snapped_to);
  if (start != goal) {
    const auto end_center = World(x, y);
    if (snapped_to != end_center) visit.points.push_back(end_center);
    int previous = -1;
    while (x != start.first || y != start.second) {
      const int direction = tiles.At(x, y).parent[SearchTiles::Offset(x, y)];
      if (previous >= 0 && previous != direction) visit.points.push_back(World(x, y));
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
