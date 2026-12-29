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
 * @file cleaning_planner.cpp
 * @brief Task-level cleaning planner implementation.
 */

#include "autonomy/planning/planner/fields2cover/cleaning_planner.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "autonomy/planning/planner/fields2cover/path_planning/constrained_connection.hpp"

namespace autonomy::planning::planner::fields2cover {
namespace {

std::unique_ptr<pp::TurningBase> MakeTurnPlanner(const Options& opt) {
  switch (opt.pp_alg) {
    case PPAlg::DUBINS_CC:
      return std::make_unique<pp::DubinsCurvesCC>();
    case PPAlg::REEDS_SHEPP:
      return std::make_unique<pp::ReedsSheppCurves>();
    case PPAlg::REEDS_SHEPP_HC:
      return std::make_unique<pp::ReedsSheppCurvesHC>();
    case PPAlg::DIFF_DRIVE:
      return std::make_unique<pp::DiffDriveTurn>();
    case PPAlg::DUBINS:
    default:
      return std::make_unique<pp::DubinsCurves>();
  }
}

void RetagSection(F2CPath* path, size_t start_idx,
                  types::PathSectionType type) {
  for (size_t i = start_idx; i < path->size(); ++i) {
    auto& st = (*path)[i];
    if (st.type != types::PathSectionType::SPIN) {
      st.type = type;
    }
  }
}

void AppendRingStates(F2CPath* path, const F2CLinearRing& ring,
                      double step_size, double speed,
                      types::PathSectionType type) {
  if (ring.size() < 2) {
    return;
  }
  const double ds = std::max(step_size, 1e-2);
  for (size_t i = 0; i + 1 < ring.size(); ++i) {
    const F2CPoint a = ring.GetGeometry(i);
    const F2CPoint b = ring.GetGeometry(i + 1);
    const double seg_len = a.Distance(b);
    if (seg_len < 1e-6) {
      continue;
    }
    const double heading = (b - a).GetAngleFromPoint();
    const int steps = std::max(1, static_cast<int>(std::ceil(seg_len / ds)));
    const double sub_len = seg_len / static_cast<double>(steps);
    for (int s = 0; s < steps; ++s) {
      const double t = static_cast<double>(s) / static_cast<double>(steps);
      path->AddState(a + (b - a) * t, heading, sub_len,
                     types::PathDirection::FORWARD, type, speed);
    }
  }
}

std::vector<F2CSwath> FlattenRouteSwaths(const F2CRoute& route) {
  std::vector<F2CSwath> flat;
  for (size_t i = 0; i < route.SizeVectorSwaths(); ++i) {
    const auto& group = route.GetSwaths(i);
    for (size_t j = 0; j < group.size(); ++j) {
      flat.push_back(group[j]);
    }
  }
  return flat;
}

F2CPath SafeConnect(const F2CRobot& robot, pp::TurningBase& turn,
                    const F2CPoint& from, double from_angle,
                    const F2CPoint& to, double to_angle,
                    const F2CCells& navigable, double clearance,
                    const pp::detail::FreeSpace& free) {
  const F2CCells* field_ptr = &navigable;
  if (free.Contains(from) && free.Contains(to)) {
    try {
      return pp::detail::SearchConnection(
          robot, turn, from, from_angle, to, to_angle, free);
    } catch (const std::exception&) {
      // Fall back to direct turn below only if unobstructed; otherwise rethrow.
    }
  }
  (void)clearance;
  F2CPath direct = pp::PathPlanning::PlanPathForConnection(
      robot, from, from_angle, F2CMultiPoint(), to, to_angle, turn, field_ptr);
  return direct;
}

}  // namespace

F2CCells ApplyExclusionZones(const F2CCells& field,
                             const F2CCells& no_go_zones,
                             const F2CCells& mop_free_zones,
                             bool is_mopping) {
  F2CCells result = field;
  if (!no_go_zones.IsEmpty()) {
    result = result.difference(no_go_zones);
  }
  if (is_mopping && !mop_free_zones.IsEmpty()) {
    result = result.difference(mop_free_zones);
  }
  return result;
}

F2CPath BuildEdgeCleanPath(const F2CCells& rings, const F2CRobot& robot,
                           double step_size) {
  F2CPath path;
  const double edge_speed = std::min(robot.GetCruiseVel(), robot.GetTurnVel() > 0.0
      ? std::max(robot.GetCruiseVel(), robot.GetTurnVel())
      : robot.GetCruiseVel());
  for (size_t c = 0; c < rings.size(); ++c) {
    const F2CCell cell = rings.GetGeometry(c);
    for (size_t r = 0; r < cell.size(); ++r) {
      AppendRingStates(&path, cell.GetGeometry(r), step_size, edge_speed,
                       types::PathSectionType::EDGE);
    }
  }
  return path;
}

void ApplyTrapezoidalVelocityProfile(F2CPath* path, double cruise_vel,
                                     double turn_vel, double max_accel,
                                     double max_decel) {
  if (path == nullptr || path->size() == 0) {
    return;
  }
  const size_t n = path->size();
  const double v_cruise = std::max(0.05, cruise_vel);
  const double v_turn = std::clamp(turn_vel, 0.05, v_cruise);
  const double accel = std::max(1e-3, max_accel);
  const double decel = std::max(1e-3, max_decel);

  std::vector<double> vmax(n, v_cruise);
  for (size_t i = 0; i < n; ++i) {
    const auto& st = (*path)[i];
    if (st.type == types::PathSectionType::SPIN) {
      vmax[i] = 0.0;
      continue;
    }
    if (st.type == types::PathSectionType::TURN ||
        st.type == types::PathSectionType::EDGE ||
        st.type == types::PathSectionType::DOCK) {
      vmax[i] = std::min(vmax[i], v_turn);
    }
    if (i + 1 < n) {
      const auto& next = (*path)[i + 1];
      if (next.type == types::PathSectionType::SPIN ||
          next.dir != st.dir ||
          F2CPoint::GetAngleDiffAbs(st.angle, next.angle) > 0.2) {
        vmax[i] = std::min(vmax[i], v_turn);
      }
    }
  }
  vmax.front() = std::min(vmax.front(), v_turn);
  vmax.back() = std::min(vmax.back(), 0.0);

  // Forward acceleration pass.
  std::vector<double> vel(n, 0.0);
  vel[0] = std::min(vmax[0], v_turn);
  for (size_t i = 1; i < n; ++i) {
    if ((*path)[i].type == types::PathSectionType::SPIN) {
      vel[i] = 0.0;
      continue;
    }
    const double ds = std::max(0.0, (*path)[i - 1].len);
    const double v_reach = std::sqrt(vel[i - 1] * vel[i - 1] + 2.0 * accel * ds);
    vel[i] = std::min(vmax[i], v_reach);
  }

  // Backward deceleration pass.
  vel[n - 1] = std::min(vel[n - 1], vmax[n - 1]);
  for (size_t i = n - 1; i > 0; --i) {
    const size_t prev = i - 1;
    if ((*path)[prev].type == types::PathSectionType::SPIN) {
      vel[prev] = 0.0;
      continue;
    }
    const double ds = std::max(0.0, (*path)[prev].len);
    const double v_allow = std::sqrt(vel[i] * vel[i] + 2.0 * decel * ds);
    vel[prev] = std::min(vel[prev], v_allow);
  }

  for (size_t i = 0; i < n; ++i) {
    (*path)[i].velocity = vel[i];
  }
}

CleaningPlan PlanCleaningTask(const F2CRobot& robot, const F2CCells& field,
                              const CleaningOptions& opt) {
  CleaningPlan plan;
  plan.navigable_area = ApplyExclusionZones(
      field, opt.no_go_zones, opt.mop_free_zones, opt.is_mopping);
  if (plan.navigable_area.IsEmpty()) {
    plan.error = "Navigable area is empty after applying exclusion zones";
    return plan;
  }

  try {
    plan.route = PlanCovRoute(robot, plan.navigable_area, opt.planner_options);
    auto turn = MakeTurnPlanner(opt.planner_options);
    const double clearance = std::max(0.0, opt.planner_options.robot_clearance);
    const pp::detail::FreeSpace free =
        pp::detail::FreeSpace::WithClearance(plan.navigable_area, clearance);

    // Optional edge-cleaning wall-follow rings.
    if (opt.enable_edge_clean) {
      const double edge_inset = std::max(clearance, 0.5 * robot.GetWidth());
      F2CCells edge_rings = plan.navigable_area.buffer(-edge_inset);
      if (edge_rings.IsEmpty()) {
        edge_rings = plan.navigable_area;
      }
      F2CPath edge_path = BuildEdgeCleanPath(edge_rings, robot, opt.edge_step_size);
      if (edge_path.size() > 0) {
        if (opt.dock_point) {
          const size_t before = plan.path.size();
          plan.path += SafeConnect(robot, *turn, *opt.dock_point, opt.dock_heading,
              edge_path[0].point, edge_path[0].angle,
              plan.navigable_area, clearance, free);
          RetagSection(&plan.path, before, types::PathSectionType::TRANSIT);
        }
        plan.path += edge_path;
      }
    }

    // Coverage swaths with exact per-swath state index spans for breakpoint resume.
    const std::vector<F2CSwath> flat_swaths = FlattenRouteSwaths(plan.route);
    plan.swath_spans.reserve(flat_swaths.size());
    for (size_t i = 0; i < flat_swaths.size(); ++i) {
      const F2CSwath& sw = flat_swaths[i];
      if (plan.path.size() > 0) {
        const auto& last = plan.path.back();
        const size_t before_conn = plan.path.size();
        plan.path += pp::PathPlanning::PlanPathForConnection(
            robot, last.AtEnd(), last.angle, F2CMultiPoint(),
            sw.StartPoint(), sw.GetInAngle(), *turn, &plan.navigable_area);
        RetagSection(&plan.path, before_conn, types::PathSectionType::TRANSIT);
      } else if (opt.dock_point) {
        const size_t before_conn = plan.path.size();
        plan.path += SafeConnect(robot, *turn, *opt.dock_point, opt.dock_heading,
            sw.StartPoint(), sw.GetInAngle(),
            plan.navigable_area, clearance, free);
        RetagSection(&plan.path, before_conn, types::PathSectionType::TRANSIT);
      }
      const size_t span_start = plan.path.size();
      plan.path.AppendSwath(sw, robot.GetCruiseVel(), types::PathSectionType::SWATH);
      plan.swath_spans.push_back({i, span_start, plan.path.size()});
    }

    // Optional return-to-dock leg.
    if (opt.dock_point && opt.return_to_dock && plan.path.size() > 0) {
      const auto& last = plan.path.back();
      const size_t before_dock = plan.path.size();
      plan.path += SafeConnect(robot, *turn, last.AtEnd(), last.angle,
          *opt.dock_point, opt.dock_heading,
          plan.navigable_area, clearance, free);
      RetagSection(&plan.path, before_dock, types::PathSectionType::DOCK);
    }

    if (opt.apply_velocity_profile) {
      ApplyTrapezoidalVelocityProfile(&plan.path, robot.GetCruiseVel(),
          opt.turn_speed, opt.max_accel, opt.max_decel);
    }

    plan.ok = (plan.path.size() > 0);
    if (!plan.ok) {
      plan.error = "Generated cleaning path is empty";
    }
  } catch (const std::exception& e) {
    plan.ok = false;
    plan.error = e.what();
  }
  return plan;
}

CleaningPlan PlanResumeFromSwath(const F2CRobot& robot,
                                 const CleaningPlan& previous_plan,
                                 size_t next_swath_index,
                                 const F2CPoint& current_pose,
                                 double current_heading,
                                 const CleaningOptions& opt) {
  CleaningPlan plan;
  plan.navigable_area = previous_plan.navigable_area;
  plan.route = previous_plan.route;
  if (plan.navigable_area.IsEmpty()) {
    plan.error = "Previous plan has empty navigable area";
    return plan;
  }

  const std::vector<F2CSwath> flat_swaths = FlattenRouteSwaths(previous_plan.route);
  if (next_swath_index >= flat_swaths.size()) {
    plan.error = "Resume swath index is out of range";
    return plan;
  }

  try {
    auto turn = MakeTurnPlanner(opt.planner_options);
    const double clearance = std::max(0.0, opt.planner_options.robot_clearance);
    const pp::detail::FreeSpace free =
        pp::detail::FreeSpace::WithClearance(plan.navigable_area, clearance);

    // Transit from current pose to the target resume swath.
    const F2CSwath& first = flat_swaths[next_swath_index];
    plan.path += SafeConnect(robot, *turn, current_pose, current_heading,
        first.StartPoint(), first.GetInAngle(),
        plan.navigable_area, clearance, free);
    RetagSection(&plan.path, 0, types::PathSectionType::TRANSIT);

    for (size_t i = next_swath_index; i < flat_swaths.size(); ++i) {
      const F2CSwath& sw = flat_swaths[i];
      if (i > next_swath_index && plan.path.size() > 0) {
        const auto& last = plan.path.back();
        const size_t before_conn = plan.path.size();
        plan.path += pp::PathPlanning::PlanPathForConnection(
            robot, last.AtEnd(), last.angle, F2CMultiPoint(),
            sw.StartPoint(), sw.GetInAngle(), *turn, &plan.navigable_area);
        RetagSection(&plan.path, before_conn, types::PathSectionType::TRANSIT);
      }
      const size_t span_start = plan.path.size();
      plan.path.AppendSwath(sw, robot.GetCruiseVel(), types::PathSectionType::SWATH);
      plan.swath_spans.push_back({i, span_start, plan.path.size()});
    }

    if (opt.dock_point && opt.return_to_dock && plan.path.size() > 0) {
      const auto& last = plan.path.back();
      const size_t before_dock = plan.path.size();
      plan.path += SafeConnect(robot, *turn, last.AtEnd(), last.angle,
          *opt.dock_point, opt.dock_heading,
          plan.navigable_area, clearance, free);
      RetagSection(&plan.path, before_dock, types::PathSectionType::DOCK);
    }

    if (opt.apply_velocity_profile) {
      ApplyTrapezoidalVelocityProfile(&plan.path, robot.GetCruiseVel(),
          opt.turn_speed, opt.max_accel, opt.max_decel);
    }

    plan.ok = (plan.path.size() > 0);
  } catch (const std::exception& e) {
    plan.ok = false;
    plan.error = e.what();
  }
  return plan;
}

}  // namespace autonomy::planning::planner::fields2cover
