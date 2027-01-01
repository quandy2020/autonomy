/* Copyright 2026 Autodriver contributors. Licensed under Apache-2.0. */
/**
 * @file constrained_connection.cpp
 * @brief Search for collision-free links and validate steering primitives.
 */

#include "autonomy/planning/planner/fields2cover/path_planning/constrained_connection.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <queue>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <vector>

#include <boost/functional/hash.hpp>

namespace autonomy::planning::planner::fields2cover::pp::detail {

bool ValidPath(const F2CPath& path, const F2CRobot& robot,
    const FreeSpace* free) {
  if (path.size() == 0) return false;
  for (size_t i = 0; i < path.size(); ++i) {
    const auto& s = path[i];
    if (!std::isfinite(s.point.GetX()) || !std::isfinite(s.point.GetY()) ||
        !std::isfinite(s.angle) || !std::isfinite(s.len) || s.len < 0.0) return false;
    if (free && !free->Segment(s.point, s.AtEnd())) return false;
    if (i + 1 < path.size()) {
      if (s.AtEnd().Distance(path[i + 1].point) > .01) return false;
      if (s.type != types::PathSectionType::SPIN &&
          path[i + 1].type != types::PathSectionType::SPIN &&
          s.dir == path[i + 1].dir && s.len > 1e-5 &&
          F2CPoint::GetAngleDiffAbs(s.angle, path[i + 1].angle) /
              s.len > 1.01 / robot.GetMinTurningRadius()) return false;
    }
  }
  return true;
}

namespace {

struct Pose { F2CPoint p; double angle; };
Pose Advance(const Pose& pose, double length, double curvature, int dir) {
  const double ds = dir * length;
  Pose next{pose.p, F2CPoint::Mod2pi(pose.angle + ds * curvature)};
  if (std::fabs(curvature) < 1e-10) {
    next.p = pose.p + F2CPoint(ds * std::cos(pose.angle), ds * std::sin(pose.angle));
  } else {
    next.p = pose.p + F2CPoint((std::sin(pose.angle + ds * curvature) - std::sin(pose.angle)) / curvature,
        (std::cos(pose.angle) - std::cos(pose.angle + ds * curvature)) / curvature);
  }
  return next;
}

F2CPath Primitive(const Pose& start, double length, double curvature,
    int dir, const F2CRobot& robot) {
  F2CPath path;
  const int count = std::max(1, static_cast<int>(std::ceil(length / .05)));
  const double step = length / count;
  Pose pose = start;
  for (int i = 0; i < count; ++i) {
    Pose next = Advance(pose, step, curvature, dir);
    path.AddState(pose.p, pose.angle, pose.p.Distance(next.p),
        static_cast<types::PathDirection>(dir), types::PathSectionType::TURN, robot.GetTurnVel());
    pose = next;
  }
  path.AddState(pose.p, pose.angle, 0.0, static_cast<types::PathDirection>(dir),
      types::PathSectionType::TURN, robot.GetTurnVel());
  return path;
}

}  // namespace

// A 2-D distance map guides the pose search around concave boundaries and holes.
// Each search edge is an integrated steering primitive, and the final edge is
// produced by the selected turn planner with the exact goal pose.
F2CPath SearchConnection(const F2CRobot& robot, TurningBase& turn,
    const F2CPoint& start, double start_angle, const F2CPoint& goal,
    double goal_angle, const FreeSpace& free) {
  auto direct = turn.CreateTurn(robot, start, start_angle, goal, goal_angle);
  if (ValidPath(direct, robot, &free)) return direct;
  if (turn.HasContinuousCurvature())
    throw std::runtime_error("No collision-free continuous-curvature connection");
  const double radius = robot.GetMinTurningRadius();
  const double grid = std::max(.75 * radius,
      std::hypot(free.max_x - free.min_x, free.max_y - free.min_y) / 400.0);
  const int nx = static_cast<int>(std::ceil((free.max_x - free.min_x) / grid)) + 1;
  const int ny = static_cast<int>(std::ceil((free.max_y - free.min_y) / grid)) + 1;
  auto PointAt = [&](int id) {return F2CPoint(free.min_x + (id % nx) * grid,
      free.min_y + (id / nx) * grid);};
  auto GridId = [&](const F2CPoint& p) {
    return std::clamp(static_cast<int>(std::lround((p.GetY() - free.min_y) / grid)), 0, ny - 1) * nx +
        std::clamp(static_cast<int>(std::lround((p.GetX() - free.min_x) / grid)), 0, nx - 1);
  };
  std::vector<uint8_t> open(static_cast<size_t>(nx) * static_cast<size_t>(ny), 0);
  for (int i = 0; i < nx * ny; ++i) open[static_cast<size_t>(i)] = free.Contains(PointAt(i)) ? 1 : 0;
  std::vector<double> distance(nx * ny, std::numeric_limits<double>::infinity());
  using Item = std::pair<double, int>;
  std::priority_queue<Item, std::vector<Item>, std::greater<Item>> queue;
  const int end = GridId(goal); distance[end] = 0.0; open[static_cast<size_t>(end)] = 1; queue.emplace(0.0, end);
  std::vector<int> grid_parent(static_cast<size_t>(nx) * static_cast<size_t>(ny), -1);
  while (!queue.empty()) {
    auto [cost, id] = queue.top(); queue.pop();
    if (cost > distance[id] + 1e-9) continue;
    for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
      const int x = id % nx + dx, y = id / nx + dy;
      if ((dx == 0 && dy == 0) || x < 0 || y < 0 || x >= nx || y >= ny) continue;
      const int next = y * nx + x;
      const double value = cost + grid * std::hypot(dx, dy);
      if (open[static_cast<size_t>(next)] && value < distance[next] && free.Segment(PointAt(id), PointAt(next))) {
        distance[next] = value;
        grid_parent[static_cast<size_t>(next)] = id;
        queue.emplace(value, next);
      }
    }
  }
  // Fast exact path for differential-drive robots: trace the Dijkstra grid
  // path, shortcut visible segments, and connect via in-place spins + straights.
  if (turn.AllowsInPlaceTurn()) {
    const int begin_id = GridId(start);
    if (!std::isfinite(distance[begin_id])) {
      throw std::runtime_error("No collision-free differential-drive connection");
    }
    std::vector<F2CPoint> raw{start};
    int cur = begin_id;
    size_t guard = 0;
    const size_t max_steps = static_cast<size_t>(nx) * static_cast<size_t>(ny) + 1;
    while (cur >= 0 && cur != end && guard++ < max_steps) {
      raw.push_back(PointAt(cur));
      cur = grid_parent[static_cast<size_t>(cur)];
    }
    raw.push_back(goal);
    std::vector<F2CPoint> simplified;
    simplified.push_back(raw.front());
    size_t anchor = 0;
    while (anchor + 1 < raw.size()) {
      size_t farthest = anchor + 1;
      for (size_t cand = raw.size() - 1; cand > anchor + 1; --cand) {
        if (free.Segment(raw[anchor], raw[cand])) {
          farthest = cand;
          break;
        }
      }
      simplified.push_back(raw[farthest]);
      anchor = farthest;
    }
    F2CPath result;
    double cur_angle = start_angle;
    for (size_t i = 0; i + 1 < simplified.size(); ++i) {
      const bool last = (i + 2 == simplified.size());
      const double next_angle = last ?
          goal_angle : (simplified[i + 1] - simplified[i]).GetAngleFromPoint();
      result += turn.CreateTurn(robot, simplified[i], cur_angle,
                                simplified[i + 1], next_angle);
      cur_angle = next_angle;
    }
    if (ValidPath(result, robot, &free)) {
      return result;
    }
    throw std::runtime_error("Failed to build valid differential-drive connection");
  }
  auto Heuristic = [&](const F2CPoint& p) {
    const double d = distance[GridId(p)];
    return std::isfinite(d) ? std::max(p.Distance(goal), d - grid) : p.Distance(goal);
  };
  // Cell, heading bin and travel direction jointly identify a search state.
  using StateKey = std::array<int, 4>;
  struct Node { Pose pose; double cost; int parent; double curvature; int dir; };
  std::vector<Node> nodes{{{start, start_angle}, 0.0, -1, 0.0, 1}};
  std::priority_queue<Item, std::vector<Item>, std::greater<Item>> frontier;
  frontier.emplace(Heuristic(start), 0);
  const double key_grid = .35 * radius;
  const auto state_key = [&](const Pose& pose, int dir) -> StateKey {
    const int x = static_cast<int>(std::lround((pose.p.GetX() - free.min_x) / key_grid));
    const int y = static_cast<int>(std::lround((pose.p.GetY() - free.min_y) / key_grid));
    const int a = static_cast<int>(std::lround(F2CPoint::Mod2pi(pose.angle) * 72.0 / (2.0 * M_PI))) % 72;
    return {x, y, a, dir < 0 ? 1 : 0};
  };
  std::unordered_map<StateKey, double, boost::hash<StateKey>> best;
  best.emplace(state_key(nodes[0].pose, 1), 0.0);
  const bool reverse = turn.AllowsReverse();
  const double length = .8 * radius;
  const auto began = std::chrono::steady_clock::now();
  size_t expanded = 0;
  while (!frontier.empty() && expanded < 100000) {
    const int id = frontier.top().second;
    frontier.pop();
    const Node current = nodes[id];
    if (current.cost > best.at(state_key(current.pose, current.dir)) + 1e-9) continue;
    ++expanded;
    if (expanded % 256 == 0 && std::chrono::steady_clock::now() - began > std::chrono::seconds(15)) break;
    if (expanded % 8 == 0 || current.pose.p.Distance(goal) < 3.0 * radius) {
      auto tail = turn.CreateTurn(robot, current.pose.p, current.pose.angle, goal, goal_angle);
      if (ValidPath(tail, robot, &free)) {
        std::vector<int> chain;
        for (int n = id; nodes[n].parent >= 0; n = nodes[n].parent) chain.push_back(n);
        F2CPath result;
        for (auto n = chain.rbegin(); n != chain.rend(); ++n) {
          const Node& edge = nodes[*n];
          result += Primitive(nodes[edge.parent].pose, length, edge.curvature, edge.dir, robot);
        }
        result += tail;
        if (ValidPath(result, robot, &free)) return result;
      }
    }
    for (int dir : {1, -1}) {
      if (dir < 0 && !reverse) continue;
      for (double steering : {-1.0, -.5, 0.0, .5, 1.0}) {
        const double curvature = steering / (1.01 * radius);
        Pose next = Advance(current.pose, length, curvature, dir);
        const double cost = current.cost + length * (dir < 0 ? 1.2 : 1.0) +
            (dir != current.dir ? .5 * radius : 0.0);
        const StateKey key = state_key(next, dir);
        auto it = best.find(key);
        if (it != best.end() && cost >= it->second - 1e-9) continue;
        auto edge = Primitive(current.pose, length, curvature, dir, robot);
        if (!ValidPath(edge, robot, &free)) continue;
        if (it == best.end()) {
          best.emplace(key, cost);
        } else {
          it->second = cost;
        }
        nodes.push_back({next, cost, id, curvature, dir});
        frontier.emplace(cost + 1.5 * Heuristic(next.p), static_cast<int>(nodes.size() - 1));
      }
    }
  }
  throw std::runtime_error("No collision-free bounded-curvature connection within search budget");
}

}  // namespace autonomy::planning::planner::fields2cover::pp::detail
