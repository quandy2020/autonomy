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
 * @file region_segmenter.cpp
 * @brief Grid region segmentation implementation.
 */

#include "autonomy/task/navigation/coverage/region_segmenter.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <utility>

#include "autonomy/task/navigation/coverage/request_exception.hpp"

namespace autonomy::task::coverage {

double RegionSegmenter::Area(const F2CCells& cells) {
  return cells.Area();
}

namespace {

/**
 * @brief Tests a cell-corner point against a rectilinear boundary loop.
 */
bool PointInLoop(int x, int y, const std::vector<std::pair<int, int>>& loop) {
  bool inside = false;
  for (std::size_t i = 0, j = loop.size() - 1; i < loop.size(); j = i++) {
    const int xi = loop[i].first;
    const int yi = loop[i].second;
    const int xj = loop[j].first;
    const int yj = loop[j].second;
    if (((yi > y) != (yj > y)) &&
        (x < (xj - xi) * (y - yi) / static_cast<double>(yj - yi) + xi)) {
      inside = !inside;
    }
  }
  return inside;
}

using GridCorner = std::pair<int, int>;
using BoundaryEdges = std::multimap<GridCorner, GridCorner>;

/**
 * @brief Groups exposed cells in one raster pass, preserving row-major order.
 * @return Boundary cell indices by room identifier, including gaps in numbering.
 */
std::vector<std::vector<int>> IndexBoundaryCells(const std::vector<int>& labels,
                                                 int width, int height) {
  std::vector<std::vector<int>> boundaries;
  for (int row = 0; row < height; ++row) {
    for (int column = 0; column < width; ++column) {
      const int index = row * width + column;
      const int room = labels[index];
      if (room < 0) continue;
      if (row > 0 && row + 1 < height && column > 0 && column + 1 < width &&
          labels[index - width] == room && labels[index + width] == room &&
          labels[index - 1] == room && labels[index + 1] == room) {
        continue;
      }
      const auto id = static_cast<std::size_t>(room);
      if (id >= boundaries.size()) boundaries.resize(id + 1);
      boundaries[id].push_back(index);
    }
  }
  return boundaries;
}

/** @brief Emits directed edges with the room on the right of each edge. */
BoundaryEdges BuildBoundaryEdges(const std::vector<int>& boundary,
                                 const std::vector<int>& labels, int width,
                                 int height) {
  BoundaryEdges edges;
  for (const int index : boundary) {
    const int row = index / width;
    const int column = index % width;
    const int room = labels[index];
    if (row + 1 == height || labels[index + width] != room) {
      edges.emplace(GridCorner{column, row + 1}, GridCorner{column + 1, row + 1});
    }
    if (column + 1 == width || labels[index + 1] != room) {
      edges.emplace(GridCorner{column + 1, row + 1}, GridCorner{column + 1, row});
    }
    if (row == 0 || labels[index - width] != room) {
      edges.emplace(GridCorner{column + 1, row}, GridCorner{column, row});
    }
    if (column == 0 || labels[index - 1] != room) {
      edges.emplace(GridCorner{column, row}, GridCorner{column, row + 1});
    }
  }
  return edges;
}

}  // namespace

std::vector<F2CCells> RegionSegmenter::MapSplit(
    const proto::OccupancyMap& map, const MapOptions& options) {
  const auto labels = LabelRooms(map, options);
  const int width = static_cast<int>(map.width());
  const int height = static_cast<int>(map.height());
  const double resolution = map.resolution();
  const double c = std::cos(map.origin_yaw());
  const double s = std::sin(map.origin_yaw());
  struct Loop {
    std::vector<std::pair<int, int>> points;
    double signed_area{0.0};
  };
  struct Room {
    double area;
    F2CCells cells;
  };
  std::vector<Room> rooms;
  for (const auto& boundary : IndexBoundaryCells(labels, width, height)) {
    if (boundary.empty()) continue;
    auto edges = BuildBoundaryEdges(boundary, labels, width, height);
    std::vector<Loop> loops;
    while (!edges.empty()) {
      Loop loop;
      const auto start_point = edges.begin()->first;
      auto current = start_point;
      std::pair<int, int> heading{0, 0};
      while (true) {
        const auto [first, last] = edges.equal_range(current);
        if (first == last) break;
        // Equal keys retain raster order at a shared corner.
        auto chosen = first;
        int chosen_rank = 5;
        for (auto candidate = first; candidate != last; ++candidate) {
          const int dx = candidate->second.first - current.first;
          const int dy = candidate->second.second - current.second;
          int rank = 0;
          if (heading.first == 0 && heading.second == 0) {
            rank = 0;
          } else if (dx == heading.second && dy == -heading.first) {
            rank = 0;  // right turn
          } else if (dx == heading.first && dy == heading.second) {
            rank = 1;  // straight
          } else if (dx == -heading.second && dy == heading.first) {
            rank = 2;  // left turn
          } else {
            rank = 3;  // reverse
          }
          if (rank < chosen_rank) {
            chosen_rank = rank;
            chosen = candidate;
            if (rank == 0) break;
          }
        }
        const auto next = chosen->second;
        edges.erase(chosen);
        heading = {next.first - current.first, next.second - current.second};
        loop.points.push_back(current);
        current = next;
        if (current == start_point) {
          break;
        }
      }
      if (loop.points.size() >= 4) {
        double twice_area = 0.0;
        for (std::size_t point = 0; point < loop.points.size(); ++point) {
          const auto& a = loop.points[point];
          const auto& b = loop.points[(point + 1) % loop.points.size()];
          twice_area += static_cast<double>(a.first) * b.second -
                        static_cast<double>(b.first) * a.second;
        }
        loop.signed_area = 0.5 * twice_area;
        loops.push_back(std::move(loop));
      }
    }
    if (loops.empty()) {
      continue;
    }
    const auto build_ring = [&](const std::vector<std::pair<int, int>>& points) {
      F2CLinearRing ring;
      for (std::size_t point = 0; point < points.size(); ++point) {
        const auto& previous = points[(point + points.size() - 1) % points.size()];
        const auto& current = points[point];
        const auto& next = points[(point + 1) % points.size()];
        const long long cross =
            (static_cast<long long>(current.first) - previous.first) *
                (static_cast<long long>(next.second) - current.second) -
            (static_cast<long long>(current.second) - previous.second) *
                (static_cast<long long>(next.first) - current.first);
        if (cross == 0) {
          continue;
        }
        const double x = static_cast<double>(current.first) * resolution;
        const double y = static_cast<double>(current.second) * resolution;
        ring.AddPoint(map.origin_x() + c * x - s * y,
                      map.origin_y() + s * x + c * y);
      }
      if (ring.size() >= 3) {
        ring.CloseRing();
      }
      return ring;
    };
    // The boundary walk keeps the region on its right, so outer loops run
    // clockwise (negative area) and holes run counter-clockwise. One cell is
    // emitted per outer loop and every contained hole is attached so the
    // planner never sweeps through a pillar or a wall stub.
    for (const auto& outer : loops) {
      if (outer.signed_area >= 0.0) {
        continue;
      }
      const double area = -outer.signed_area * resolution * resolution;
      if (area < options.min_area) {
        continue;
      }
      F2CLinearRing ring = build_ring(outer.points);
      if (ring.size() < 4) {
        continue;
      }
      F2CCell cell(ring);
      for (const auto& hole : loops) {
        if (hole.signed_area <= 0.0) {
          continue;
        }
        if (!PointInLoop(hole.points.front().first,
                         hole.points.front().second, outer.points)) {
          continue;
        }
        F2CLinearRing hole_ring = build_ring(hole.points);
        if (hole_ring.size() >= 4) {
          cell.AddRing(hole_ring);
        }
      }
      rooms.push_back(Room{area, F2CCells(cell)});
    }
  }

  std::sort(rooms.begin(), rooms.end(),
            [](const Room& a, const Room& b) { return a.area > b.area; });
  if (rooms.size() > static_cast<std::size_t>(options.max_regions)) {
    rooms.resize(static_cast<std::size_t>(options.max_regions));
  }
  std::vector<F2CCells> result;
  result.reserve(rooms.size());
  for (auto& room : rooms) {
    result.push_back(std::move(room.cells));
  }
  if (result.empty()) {
    throw RequestException("Map segmentation found no free-space rooms");
  }
  return result;
}

std::vector<F2CCells> RegionSegmenter::GridSplit(const F2CCells& field,
                                                 const Options& options) {
  if (options.columns < 1 || options.columns > 8 || options.rows < 1 ||
      options.rows > 8) {
    throw RequestException("Region grid must be 1..8 by 1..8");
  }
  if (field.IsEmpty() || Area(field) <= 1e-6) {
    throw RequestException("Region split requires a non-empty field");
  }

  const auto bounds = field.GetEnvelope();
  const double width = bounds.Width() / options.columns;
  const double height = bounds.Height() / options.rows;
  if (width <= 1e-6 || height <= 1e-6) {
    throw RequestException("Field is too small for the requested region grid");
  }

  std::vector<F2CCells> regions;
  regions.reserve(static_cast<std::size_t>(options.columns * options.rows));
  for (int row = 0; row < options.rows; ++row) {
    for (int column = 0; column < options.columns; ++column) {
      const double left = bounds.MinX + width * static_cast<double>(column);
      const double bottom = bounds.MinY + height * static_cast<double>(row);
      F2CLinearRing ring;
      ring.AddPoint(left, bottom);
      ring.AddPoint(left + width, bottom);
      ring.AddPoint(left + width, bottom + height);
      ring.AddPoint(left, bottom + height);
      ring.CloseRing();
      regions.push_back(F2CCells(F2CCell(ring)));
    }
  }
  if (regions.empty()) {
    throw RequestException("Region split produced no regions");
  }
  return regions;
}

}  // namespace autonomy::task::coverage
