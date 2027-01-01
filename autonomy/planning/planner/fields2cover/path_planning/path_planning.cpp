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
 * @file path_planning.cpp
 * @brief Connect ordered swaths with feasible robot turns.
 *
 * Ported from Fields2Cover (BSD-3, Wageningen University).
 */

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <vector>
#include "autonomy/planning/planner/fields2cover/path_planning/constrained_connection.hpp"
#include "autonomy/planning/planner/fields2cover/path_planning/path_planning.hpp"
#include "autonomy/planning/planner/fields2cover/path_planning/rounded_track.hpp"

namespace autonomy::planning::planner::fields2cover::pp {

namespace {

F2CPath PlanPathForConnectionWithFreeSpace(const F2CRobot& robot,
    const F2CPoint& p1, double ang1,
    const F2CMultiPoint& mp,
    const F2CPoint& p2, double ang2,
    TurningBase& turn, const F2CCells* field,
    const detail::FreeSpace* cached_free) {
  std::vector<F2CPoint> pts{p1};
  const std::vector<F2CPoint> mid = mp.ToVectorPoint();
  pts.insert(pts.end(), mid.begin(), mid.end());
  pts.push_back(p2);

  // A track close to the straight hop isn't a detour, so drive it direct; a
  // short-hop reversal is the same call, since no fillet can round a u-turn.
  double max_dev = 0.0;
  for (size_t i = 1; i + 1 < pts.size(); ++i) {
    max_dev = std::max(max_dev, pts[i].Distance(F2CLineString(p1, p2)));
  }
  bool direct = max_dev < robot.GetDirectHopMaxDev();
  if (!direct) {
    const double reversal = F2CPoint::GetAngleDiffAbs(ang1, ang2);
    const double hop = p1.Distance(p2);
    direct = reversal > robot.GetReversalSweep() && hop < robot.GetUturnMaxHop();
  }
  const auto checked = [&](const F2CPath& candidate) {
    // A valid connection must meet both swath headings as well as its geometry.
    // Otherwise a terminal straight can leave a square corner at the swath.
    const bool headings_match = candidate.size() > 0 &&
        F2CPoint::GetAngleDiffAbs(candidate[0].angle, ang1) < 1e-4 &&
        F2CPoint::GetAngleDiffAbs(candidate.back().angle, ang2) < 1e-4;

    if (cached_free) {
      if (headings_match && detail::ValidPath(candidate, robot, cached_free)) {
        return candidate;
      }
      return detail::SearchConnection(robot, turn, p1, ang1, p2, ang2, *cached_free);
    }
    if (field) {
      detail::FreeSpace free(*field);
      if (headings_match && detail::ValidPath(candidate, robot, &free)) return candidate;
      return detail::SearchConnection(robot, turn, p1, ang1, p2, ang2, free);
    }
    if (headings_match && detail::ValidPath(candidate, robot)) return candidate;
    auto corridor = F2CCells::buffer(F2CLineString(pts),
        robot.GetMaxCornerCut() + 2.0 * robot.GetMinTurningRadius());
    detail::FreeSpace free(corridor);
    return detail::SearchConnection(robot, turn, p1, ang1, p2, ang2, free);
  };
  if (direct) return checked(turn.CreateTurn(robot, p1, ang1, p2, ang2));

  // Otherwise follow the detour, rounding its corners, rather than cutting
  // across ground the route deliberately routed around.
  const std::vector<F2CPoint> poly =
      F2CLineString(pts).simplify(robot.GetTrackSimplifyTol()).ToVectorPoint();
  if (poly.size() < 2) {
    return {};
  }

  F2CPath path;
  detail::AppendRoundedTrack(path, poly, robot, turn, robot.GetMaxCornerCut(),
      turn.HasContinuousCurvature(), ang1, ang2);
  return checked(path);
}

F2CPath PlanPathForConnectionSwathsWithFreeSpace(const F2CRobot& robot,
    const F2CSwaths& s1,
    const F2CMultiPoint& mp,
    const F2CSwaths& s2,
    TurningBase& turn, const F2CCells* field,
    const detail::FreeSpace* cached_free) {
  F2CPoint p1, p2;
  double ang1, ang2;

  if (s1.size() > 0) {
    p1 = s1.back().EndPoint();
    ang1 = s1.back().GetOutAngle();
  } else if (mp.size() > 0) {
    p1 = mp[0];
    ang1 = mp.GetOutAngle(0);
  } else {
    return {};
  }
  if (s2.size() > 0) {
    p2 = s2[0].StartPoint();
    ang2 = s2[0].GetInAngle();
  } else if (mp.size() > 0) {
    p2 = mp.GetLastPoint();
    ang2 = mp.GetInAngle(mp.size() - 1);
  } else {
    return {};
  }
  return PlanPathForConnectionWithFreeSpace(
      robot, p1, ang1, mp, p2, ang2, turn, field, cached_free);
}

}  // namespace

F2CPath PathPlanning::PlanPath(const F2CRobot& robot,
    const F2CRoute& route, TurningBase& turn, double clearance) {
  F2CPath path;
  if (!std::isfinite(clearance) || clearance < 0.0) {
    throw std::invalid_argument("Clearance must be finite and nonnegative");
  }
  const F2CCells* field = route.GetField() ? &*route.GetField() : nullptr;
  std::optional<detail::FreeSpace> cached_free;
  if (field) {
    cached_free.emplace(detail::FreeSpace::WithClearance(*field, clearance));
  }
  const detail::FreeSpace* free_ptr = cached_free ? &*cached_free : nullptr;
  const F2CSwaths empty_swaths;
  for (size_t i = 0; i < route.SizeVectorSwaths(); ++i) {
    const auto& prev_swaths = i > 0 ? route.GetSwaths(i - 1) : empty_swaths;
    path += PlanPathForConnectionSwathsWithFreeSpace(robot,
        prev_swaths, route.GetConnection(i), route.GetSwaths(i), turn, field,
        free_ptr);
    const auto& group = route.GetSwaths(i);
    for (size_t j = 0; j < group.size(); ++j) {
      if (j > 0) {
        path += PlanPathForConnectionWithFreeSpace(robot, group[j - 1].EndPoint(),
            group[j - 1].GetOutAngle(), F2CMultiPoint(), group[j].StartPoint(),
            group[j].GetInAngle(), turn, field, free_ptr);
      }
      path.AppendSwath(group[j], robot.GetCruiseVel());
    }
  }
  if (route.SizeConnections() > route.SizeVectorSwaths()) {
    path += PlanPathForConnectionSwathsWithFreeSpace(robot,
      route.GetLastSwaths(), route.GetLastConnection(), F2CSwaths(), turn, field,
      free_ptr);
  }
  // Connection checks alone do not cover the interior of the work strips.
  if (clearance > 0.0 && path.size() > 0 &&
      (!free_ptr || !detail::ValidPath(path, robot, free_ptr))) {
    throw std::runtime_error("Route violates the required clearance");
  }
  return path;
}

F2CPath PathPlanning::PlanPath(const F2CRobot& robot,
    const F2CSwaths& swaths, TurningBase& turn) {
  F2CPath path;
  if (swaths.size() > 1) {
    for (size_t i = 0; i < swaths.size()-1; ++i) {
      path.AppendSwath(swaths[i], robot.GetCruiseVel());
      F2CPath turn_path = turn.CreateTurn(robot,
          swaths[i].EndPoint(), swaths[i].GetOutAngle(),
          swaths[i + 1].StartPoint(), swaths[i + 1].GetInAngle());
      path += turn_path.discretize(turn.GetDiscretization());
    }
  }
  if (swaths.size() > 0) {
    path.AppendSwath(swaths.back(), robot.GetCruiseVel());
  }
  return path;
}

F2CPath PathPlanning::PlanPathForConnection(const F2CRobot& robot,
    const F2CSwaths& s1,
    const F2CMultiPoint& mp,
    const F2CSwaths& s2,
    TurningBase& turn, const F2CCells* field) {
  return PlanPathForConnectionSwathsWithFreeSpace(
      robot, s1, mp, s2, turn, field, nullptr);
}

F2CPath PathPlanning::PlanPathForConnection(const F2CRobot& robot,
    const F2CPoint& p1, double ang1,
    const F2CMultiPoint& mp,
    const F2CPoint& p2, double ang2,
    TurningBase& turn, const F2CCells* field) {
  return PlanPathForConnectionWithFreeSpace(
      robot, p1, ang1, mp, p2, ang2, turn, field, nullptr);
}

double PathPlanning::GetSmoothTurningRadius(const F2CRobot& robot) {
  return robot.GetSmoothTurningRadius();
}

}  // namespace autonomy::planning::planner::fields2cover::pp
