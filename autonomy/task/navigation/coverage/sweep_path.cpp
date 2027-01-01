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
 * @file sweep_path.cpp
 * @brief Sweep turns and free-space detours.
 */

#include "autonomy/task/navigation/coverage/sweep_path.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>
#include <utility>
#include <vector>

#include "autonomy/common/math/math_utils.hpp"
#include "autonomy/planning/planner/fields2cover/path_planning/constrained_connection.hpp"
#include "autonomy/task/navigation/coverage/planning_trace.hpp"
#include "autonomy/task/navigation/coverage/request_exception.hpp"

namespace autonomy::task::coverage {
namespace {
using f2c::pp::detail::FreeSpace;

/**
 * @brief Append one straight state so the exporter samples the whole line.
 */
void AddLine(F2CPath& path, const F2CPoint& from, const F2CPoint& to,
             f2c::types::PathSectionType type, double velocity) {
  const double length = from.Distance(to);
  if (length < 1e-9) {
    return;
  }
  const double heading =
      std::atan2(to.GetY() - from.GetY(), to.GetX() - from.GetX());
  path.AddState(from, heading, length, f2c::types::PathDirection::FORWARD, type,
                velocity);
}

/**
 * @brief Find a collision-free polyline between two points in a room.
 *
 * A strip change can happen across a concave room boundary.  The old code
 * joined those strip ends with one straight line, which is fine for a convex
 * room but cuts through the notch of an L- or U-shaped room.  Search a small
 * eight-connected grid and then remove redundant vertices with a visibility
 * check.  The grid is only used for the rare long link; normal U-turns still
 * use the analytic half-circle below.
 */
std::vector<F2CPoint> RouteAround(const F2CPoint& from, const F2CPoint& to,
                                  const FreeSpace& free) {
  const double span_x = free.max_x - free.min_x;
  const double span_y = free.max_y - free.min_y;
  if (!(span_x > 1e-6) || !(span_y > 1e-6)) {
    return {};
  }
  constexpr double kResolution = 0.05;
  const double columns = std::ceil(span_x / kResolution) + 1;
  const double rows = std::ceil(span_y / kResolution) + 1;
  if (columns * rows > std::numeric_limits<int>::max()) return {};
  const int nx = static_cast<int>(columns);
  const int ny = static_cast<int>(rows);
  const int count = nx * ny;
  const auto point_at = [&](int id) {
    return F2CPoint(free.min_x + (id % nx) * kResolution,
                    free.min_y + (id / nx) * kResolution);
  };
  std::vector<unsigned char> open(static_cast<std::size_t>(count));
  int start = -1;
  int goal = -1;
  double start_distance = std::numeric_limits<double>::infinity();
  double goal_distance = std::numeric_limits<double>::infinity();
  // Select both endpoints in raster order to preserve ties without two
  // additional grid scans and a pair of native point allocations per cell.
  for (int id = 0; id < count; ++id) {
    const auto point = point_at(id);
    if (!free.Contains(point)) continue;
    open[id] = 1;
    const double departure = from.Distance(point);
    const double arrival = to.Distance(point);
    if (departure < start_distance) {
      start_distance = departure;
      start = id;
    }
    if (arrival < goal_distance) {
      goal_distance = arrival;
      goal = id;
    }
  }
  if (start < 0 || goal < 0) {
    TracePlan("route: no open grid start=%d goal=%d\n", start, goal);
    return {};
  }
  std::vector<double> cost(static_cast<std::size_t>(count),
                           std::numeric_limits<double>::infinity());
  std::vector<int> parent(static_cast<std::size_t>(count), -1);
  using Item = std::pair<double, int>;
  std::priority_queue<Item, std::vector<Item>, std::greater<Item>> frontier;
  cost[static_cast<std::size_t>(start)] = 0.0;
  frontier.emplace(0.0, start);
  constexpr int kDx[8] = {1, 1, 0, -1, -1, -1, 0, 1};
  constexpr int kDy[8] = {0, 1, 1, 1, 0, -1, -1, -1};
  while (!frontier.empty()) {
    const auto [priority, id] = frontier.top();
    frontier.pop();
    if (priority > cost[static_cast<std::size_t>(id)] + 1e-9) {
      continue;
    }
    if (id == goal) {
      break;
    }
    const int x = id % nx;
    const int y = id / nx;
    for (int direction = 0; direction < 8; ++direction) {
      const int next_x = x + kDx[direction];
      const int next_y = y + kDy[direction];
      if (next_x < 0 || next_y < 0 || next_x >= nx || next_y >= ny) {
        continue;
      }
      const int next = next_y * nx + next_x;
      if (!open[static_cast<std::size_t>(next)]) {
        continue;
      }
      // Do not squeeze diagonally through a one-cell corner.
      if (kDx[direction] != 0 && kDy[direction] != 0 &&
          (!open[static_cast<std::size_t>(y * nx + next_x)] ||
           !open[static_cast<std::size_t>(next_y * nx + x)])) {
        continue;
      }
      const double next_cost =
          cost[static_cast<std::size_t>(id)] +
          kResolution * std::hypot(static_cast<double>(kDx[direction]),
                                   static_cast<double>(kDy[direction]));
      if (next_cost + 1e-9 >= cost[static_cast<std::size_t>(next)]) {
        continue;
      }
      if (!free.Segment(point_at(id), point_at(next))) continue;
      cost[static_cast<std::size_t>(next)] = next_cost;
      parent[static_cast<std::size_t>(next)] = id;
      frontier.emplace(next_cost, next);
    }
  }
  if (start != goal && parent[static_cast<std::size_t>(goal)] < 0) {
    TracePlan("route: no path\n");
    return {};
  }
  // Reverse integer indices so each native point is constructed only once.
  std::vector<int> nodes;
  for (int id = goal;; id = parent[id]) {
    nodes.push_back(id);
    if (id == start) break;
  }
  std::vector<F2CPoint> points;
  points.reserve(nodes.size() + 2);
  points.push_back(from);
  for (auto it = nodes.rbegin(); it != nodes.rend(); ++it) {
    points.push_back(point_at(*it));
  }
  points.push_back(to);
  if (!free.Segment(from, points[1]) ||
      !free.Segment(points[points.size() - 2], to)) {
    TracePlan("route: endpoint segment failed\n");
    return {};
  }
  std::vector<F2CPoint> simplified;
  std::size_t current = 0;
  while (current + 1 < points.size()) {
    std::size_t next = points.size() - 1;
    for (; next > current + 1; --next) {
      if (free.Segment(points[current], points[next])) {
        break;
      }
    }
    simplified.push_back(points[current]);
    current = next;
  }
  simplified.push_back(points.back());
  return simplified;
}

/**
 * @brief Add a half-circle U-turn between two neighbouring swath ends.
 *
 * The arc uses half the gap between the two lines, which is exactly the shape
 * of the reference boustrophedon sweep: the pass ends, the robot curves
 * through the gap and starts the next pass facing the other way. The arc is
 * sampled into short segments so the exported path is smooth.
 * @return True when every sampled point stays inside @p free.
 */
bool AddUTurn(F2CPath& path, const F2CPoint& from, const F2CPoint& to,
              const F2CCells& free, double velocity, double min_radius = 0.0,
              const F2CPoint& outward = F2CPoint(0.0, 0.0)) {
  const double chord = from.Distance(to);
  if (chord < 1e-6) {
    return false;
  }
  // Only a real hairpin (about one row spacing) is drawn as an arc.  A longer
  // chord would produce a metre-wide loop around a pillar.
  if (chord > 0.5) {
    return false;
  }
  if (min_radius > 0.0 && 0.5 * chord < 0.98 * min_radius) {
    return false;
  }
  const double radius = 0.5 * chord;
  const F2CPoint center((from.GetX() + to.GetX()) * 0.5,
                        (from.GetY() + to.GetY()) * 0.5);
  const double start_angle =
      std::atan2(from.GetY() - center.GetY(), from.GetX() - center.GetX());
  // Both halves of the hairpin stay inside a wide room.  Prefer the one that
  // bulges past the pass end instead of curling back into the swept area:
  // the operator sees an outward arc at every row end.
  F2CPath best;
  bool have_best = false;
  double best_score = -std::numeric_limits<double>::max();
  for (const double sweep : {M_PI, -M_PI}) {
    const int steps =
        std::min(160, std::max(12, static_cast<int>(std::ceil(std::abs(sweep) *
                                                              radius / 0.01))));
    F2CPath candidate;
    F2CPoint previous = from;
    bool inside = true;
    for (int step = 1; step <= steps; ++step) {
      const double ratio = static_cast<double>(step) / steps;
      const double angle = start_angle + sweep * ratio;
      const F2CPoint current(center.GetX() + radius * std::cos(angle),
                             center.GetY() + radius * std::sin(angle));
      if (!free.IsPointIn(current)) {
        inside = false;
        break;
      }
      AddLine(candidate, previous, current, f2c::types::PathSectionType::TURN,
              velocity);
      previous = current;
    }
    if (!inside) {
      continue;
    }
    const double mid_angle = start_angle + 0.5 * sweep;
    const double score =
        (center.GetX() + radius * std::cos(mid_angle)) * outward.GetX() +
        (center.GetY() + radius * std::sin(mid_angle)) * outward.GetY();
    if (!have_best || score > best_score) {
      best = candidate;
      best_score = score;
      have_best = true;
    }
  }
  if (!have_best) {
    return false;
  }
  path += best;
  return true;
}

}  // namespace

F2CPath BuildSweepPath(const F2CSwaths& swaths, const F2CCells& free,
                       double velocity, SweepTurns& turns,
                       const F2CRobot* robot,
                       f2c::pp::TurningBase* turn_planner) {
  turns = {};
  F2CPath path;
  const FreeSpace free_space(free);
  F2CPoint previous_end;
  double previous_angle = 0.0;
  bool have_previous = false;
  for (const auto& swath : swaths) {
    const auto& line = swath.GetPath();
    if (line.size() < 2 || line.Length() < 1e-6) {
      continue;
    }
    const auto start = line.StartPoint();
    const auto end = line.EndPoint();
    if (have_previous) {
      F2CPath turn;
      bool turned = false;
      const double dx = start.GetX() - previous_end.GetX();
      const double dy = start.GetY() - previous_end.GetY();
      // Neighbouring passes are one row apart.  Clip differences leave the two
      // ends a fraction of a metre out of alignment, which turned the hairpin
      // into an oblique hook.  Walk along the row to the next start column and
      // draw the half circle there; that is the rounded turn of the reference
      // boustrophedon.
      const bool hairpin =
          std::abs(dy) > 1e-6 && std::abs(dy) <= 0.35 && std::abs(dx) <= 2.5;
      if (hairpin) {
        F2CPoint from = previous_end;
        if (std::abs(dx) > 1e-3) {
          const F2CPoint aligned(start.GetX(), previous_end.GetY());
          if (free.IsPointIn(aligned)) {
            AddLine(turn, previous_end, aligned,
                    f2c::types::PathSectionType::TURN, velocity);
            from = aligned;
          }
        }
        const F2CPoint outward(std::cos(previous_angle),
                               std::sin(previous_angle));
        turned = AddUTurn(turn, from, start, free, velocity, 0.0, outward);
        if (!turned) {
          turn = F2CPath();
        }
      }
      // A change of strip needs a steered join; the bounded-curvature planner
      // gives one when the room has space for the loop.
      if (!turned && !hairpin && robot != nullptr && turn_planner != nullptr) {
        try {
          turn = f2c::pp::PathPlanning::PlanPathForConnection(
              *robot, previous_end, previous_angle, F2CMultiPoint(), start,
              (end - start).GetAngleFromPoint(), *turn_planner, &free);
          turned = turn.size() > 1;
        } catch (const std::exception&) {
          turn = F2CPath();
          turned = false;
        }
      }
      if (!turned) {
        turned =
            previous_end.Distance(start) <= 0.9 &&
            AddUTurn(turn, previous_end, start, free, velocity,
                     robot != nullptr ? robot->GetMinTurningRadius() : 0.0);
      }
      if (!turned) {
        // Consecutive passes of different strips do not share an end line.
        // Run along the pass direction to the point beside the next start,
        // then turn there; this keeps the junction an arc instead of a pivot.
        const double heading =
            std::atan2(end.GetY() - start.GetY(), end.GetX() - start.GetX());
        const F2CPoint direction(std::cos(heading), std::sin(heading));
        const F2CPoint offset = previous_end - start;
        const double along = ::autonomy::common::math::InnerProd(
            offset.GetX(), offset.GetY(), direction.GetX(), direction.GetY());
        const F2CPoint staging(start.GetX() + direction.GetX() * along,
                               start.GetY() + direction.GetY() * along);
        if (previous_end.Distance(staging) < 0.9 && free.IsPointIn(staging) &&
            staging.Distance(start) <= 0.9) {
          turn = F2CPath();
          AddLine(turn, previous_end, staging,
                  f2c::types::PathSectionType::TURN, velocity);
          turned =
              AddUTurn(turn, staging, start, free, velocity,
                       robot != nullptr ? robot->GetMinTurningRadius() : 0.0);
        }
      }
      if (turned) {
        for (const auto& state : turn) {
          if (!free_space.Segment(state.point, state.AtEnd())) {
            turned = false;
            break;
          }
        }
      }
      if (turned) {
        path += turn;
        ++turns.arcs;
      } else if (!free_space.Segment(previous_end, start)) {
        // A dynamic obstacle sits between the two passes. Straight runs keep
        // the common case fast, but a blocked join must go around the hole
        // instead of driving through it.
        const auto route = RouteAround(previous_end, start, free_space);
        if (route.size() < 2) {
          throw RequestException(
              "No traversable connection between sweep passes");
        }
        for (std::size_t i = 1; i < route.size(); ++i) {
          AddLine(path, route[i - 1], route[i],
                  f2c::types::PathSectionType::TURN, velocity);
        }
        TracePlan("coverage: routed link via %zu points\n", route.size());
        ++turns.detours;
      } else {
        // Inside a room the next pass is reached with a straight run and an
        // in-place turn: an A* detour per gap drew the diagonal scrawl and
        // dominated plan time on obstacle-dense maps.
        // No room for the arc: rotate in place instead of leaving the room.
        TracePlan("pivot %.2f,%.2f -> %.2f,%.2f chord %.2f\n",
                  previous_end.GetX(), previous_end.GetY(), start.GetX(),
                  start.GetY(), previous_end.Distance(start));
        path.AddState(previous_end,
                      std::atan2(start.GetY() - previous_end.GetY(),
                                 start.GetX() - previous_end.GetX()),
                      0.0, f2c::types::PathDirection::FORWARD,
                      f2c::types::PathSectionType::TURN, velocity);
        AddLine(path, previous_end, start, f2c::types::PathSectionType::TURN,
                velocity);
        ++turns.pivots;
      }
    }
    // Seal the arrival at the pass start: the join ends with the approach
    // heading while the pass has its own heading.  A zero-length state makes
    // that change a pivot at the pass start instead of an impossible kink.
    if (have_previous && path.size() > 0 &&
        path.AtEnd().Distance(start) < 1e-6) {
      path.AddState(start, path.back().angle, 0.0,
                    f2c::types::PathDirection::FORWARD,
                    f2c::types::PathSectionType::TURN, velocity);
    }
    AddLine(path, start, end, f2c::types::PathSectionType::SWATH, velocity);
    previous_end = end;
    previous_angle = (end - start).GetAngleFromPoint();
    have_previous = true;
  }
  return path;
}

}  // namespace autonomy::task::coverage
