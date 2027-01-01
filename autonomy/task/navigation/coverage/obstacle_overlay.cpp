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
 * @file obstacle_overlay.cpp
 * @brief Rasterizes operator exclusions without modifying the source grid.
 */

#include "autonomy/task/navigation/coverage/obstacle_overlay.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

#include "autonomy/planning/planner/fields2cover/utils/spatial_index.hpp"
#include "autonomy/task/navigation/coverage/request_exception.hpp"

namespace autonomy::task::coverage {
namespace {

/** @brief Borrows polygon vertices for the duration of rasterization. */
struct ObstacleRing {
  const proto::Coordinates& polygon;
  double min_x{std::numeric_limits<double>::infinity()};
  double max_x{-std::numeric_limits<double>::infinity()};
  double min_y{std::numeric_limits<double>::infinity()};
  double max_y{-std::numeric_limits<double>::infinity()};

  /** @brief Preserves the half-open crossing rule for cell centers on edges. */
  bool Contains(double x, double y) const {
    if (x < min_x || x > max_x || y < min_y || y >= max_y) return false;
    bool inside = false;
    const int count = polygon.coordinates_size();
    for (int i = 0, j = count - 1; i < count; j = i++) {
      const auto& a = polygon.coordinates(i);
      const auto& b = polygon.coordinates(j);
      const double xi = a.axis1(), yi = a.axis2();
      const double xj = b.axis1(), yj = b.axis2();
      if ((yi > y) != (yj > y) && x < (xj - xi) * (y - yi) / (yj - yi) + xi) {
        inside = !inside;
      }
    }
    return inside;
  }
};

/** @brief Copies the grid only on the first changed occupancy value. */
std::optional<proto::OccupancyMap> RasterizeObstacles(
    const proto::OccupancyMap& map, const proto::CoverageRequest& goal) {
  if (goal.polygons_size() <= 1 || map.width() == 0 || map.height() == 0) {
    return std::nullopt;
  }
  if (map.data_size() / map.width() < map.height() ||
      !std::isfinite(map.origin_yaw())) {
    throw RequestException("Invalid obstacle raster dimensions or rotation");
  }
  std::vector<ObstacleRing> rings;
  rings.reserve(goal.polygons_size() - 1);
  for (int i = 1; i < goal.polygons_size(); ++i) {
    const auto& polygon = goal.polygons(i);
    if (polygon.coordinates_size() < 3) continue;
    ObstacleRing ring{polygon};
    for (const auto& point : polygon.coordinates()) {
      const double x = point.axis1();
      const double y = point.axis2();
      if (!std::isfinite(x) || !std::isfinite(y)) {
        throw RequestException("Nonfinite obstacle coordinate");
      }
      ring.min_x = std::min(ring.min_x, x);
      ring.max_x = std::max(ring.max_x, x);
      ring.min_y = std::min(ring.min_y, y);
      ring.max_y = std::max(ring.max_y, y);
    }
    rings.push_back(ring);
  }
  if (rings.empty()) return std::nullopt;

  using Index = autonomy::planning::planner::fields2cover::SpatialIndex;
  constexpr std::size_t kMinIndexedRings = 64;
  std::optional<Index> obstacles;
  if (rings.size() >= kMinIndexedRings) {
    std::vector<Index::Entry> entries;
    entries.reserve(rings.size());
    for (std::size_t i = 0; i < rings.size(); ++i) {
      const auto& ring = rings[i];
      entries.emplace_back(Index::Box(Index::Point(ring.min_x, ring.min_y),
                                      Index::Point(ring.max_x, ring.max_y)),
                           i);
    }
    obstacles.emplace(entries);
  }
  const auto occupied = [&](double x, double y) {
    if (obstacles) {
      return obstacles->AnyContaining(
          x, y, [&](std::size_t i) { return rings[i].Contains(x, y); });
    }
    return std::any_of(rings.begin(), rings.end(),
                       [&](const auto& ring) { return ring.Contains(x, y); });
  };

  const double cosine = std::cos(map.origin_yaw());
  const double sine = std::sin(map.origin_yaw());
  const double resolution = map.resolution();
  const int width = static_cast<int>(map.width());
  const int height = static_cast<int>(map.height());
  std::optional<proto::OccupancyMap> overlay;
  for (int row = 0; row < height; ++row) {
    const double local_y = (row + 0.5) * resolution;
    for (int column = 0; column < width; ++column) {
      const int index = row * width + column;
      if (map.data(index) == 100) continue;
      const double local_x = (column + 0.5) * resolution;
      const double x = map.origin_x() + cosine * local_x - sine * local_y;
      const double y = map.origin_y() + sine * local_x + cosine * local_y;
      if (!occupied(x, y)) continue;
      if (!overlay) overlay.emplace(map);
      overlay->set_data(index, 100);
    }
  }
  return overlay;
}

}  // namespace

std::optional<proto::OccupancyMap> BuildObstacleOverlay(
    const proto::CoverageRequest& request) {
  return RasterizeObstacles(request.map(), request);
}

proto::OccupancyMap ApplyObstaclePolygons(const proto::OccupancyMap& map,
                                          const proto::CoverageRequest& goal) {
  auto overlay = RasterizeObstacles(map, goal);
  if (overlay) return std::move(*overlay);
  return map;
}

}  // namespace autonomy::task::coverage
