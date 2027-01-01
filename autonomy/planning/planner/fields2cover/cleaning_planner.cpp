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
#include <memory>
#include <stdexcept>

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

using types::PathSectionType;
using pp::detail::FreeSpace;

/**
 * @brief Connect two poses without relaxing the mission clearance on failure.
 * @throws std::runtime_error If either endpoint or the turn is infeasible.
 */
void AppendConnection(F2CPath* path, const F2CRobot& robot,
                      pp::TurningBase& turn, const FreeSpace& free_space,
                      const F2CPoint& from, double from_angle,
                      const F2CPoint& to, double to_angle,
                      PathSectionType section) {
  if (!free_space.Contains(from) || !free_space.Contains(to)) {
    throw std::runtime_error("Connection endpoint violates clearance");
  }
  if (from.Distance(to) < 1e-8 &&
      F2CPoint::GetAngleDiffAbs(from_angle, to_angle) < 1e-8) {
    return;
  }
  const size_t start = path->size();
  *path += pp::detail::SearchConnection(robot, turn, from, from_angle, to,
                                        to_angle, free_space);
  RetagSection(path, start, section);
}

/**
 * @brief Join independent rings through free space and turn at each corner.
 * @param[in] trim Corner setback in metres, zero for in-place rotations.
 */
F2CPath ConnectRings(const F2CCells& rings, const F2CRobot& robot,
                     double step_size, double trim, pp::TurningBase& turn,
                     const FreeSpace& free_space) {
  if (!std::isfinite(step_size) || step_size <= 0.0) {
    throw std::invalid_argument("Edge step must be finite and positive");
  }
  F2CPath path;
  const double speed = std::min(robot.GetCruiseVel(), robot.GetTurnVel());
  for (const auto& cell : rings) {
    for (const auto& ring : cell) {
      const size_t ring_start = path.size();
      std::optional<size_t> first_edge;
      for (size_t i = 1; i < ring.size(); ++i) {
        const auto start = ring.GetGeometry(i - 1);
        const auto end = ring.GetGeometry(i);
        const double length = start.Distance(end);
        if (length < 1e-6) {
          continue;
        }
        const double inset = std::min(trim, 0.4 * length);
        const auto direction = (end - start) * (1.0 / length);
        const auto entry = start + direction * inset;
        const double heading = direction.GetAngleFromPoint();
        if (path.size() > 0) {
          const auto& last = path.back();
          AppendConnection(&path, robot, turn, free_space, last.AtEnd(),
                           last.angle, entry, heading,
                           path.size() == ring_start ? PathSectionType::TRANSIT
                                                     : PathSectionType::TURN);
        }
        if (!first_edge) {
          first_edge = path.size();
        }
        const double distance = length - 2.0 * inset;
        const size_t count = static_cast<size_t>(
            std::max(1.0, std::ceil(distance / std::max(0.01, step_size))));
        const double step = distance / count;
        for (size_t j = 0; j < count; ++j) {
          path.AddState(entry + direction * (step * j), heading, step,
                        types::PathDirection::FORWARD, PathSectionType::EDGE,
                        speed);
        }
      }
      if (trim > 0.0 && first_edge) {
        const auto first = path[*first_edge];
        const auto& last = path.back();
        AppendConnection(&path, robot, turn, free_space, last.AtEnd(),
                         last.angle, first.point, first.angle,
                         PathSectionType::TURN);
      }
    }
  }
  return path;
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
  pp::DiffDriveTurn turn;
  // Hole boundaries are excluded by FreeSpace. Keep the centre just inside.
  return ConnectRings(rings.buffer(-1e-5), robot, step_size, 0.0, turn,
                      FreeSpace(rings));
}

namespace {

/**
 * @brief Append a work strip only after finding a feasible approach.
 * @param[in,out] plan Mission with global, zero-based resume indices.
 * @param[in] index Strip index in the flattened route, including recovery.
 */
void AppendWorkStrip(CleaningPlan* plan, const F2CRobot& robot,
                     pp::TurningBase& turn, const FreeSpace& free_space,
                     const F2CSwath& swath, size_t index) {
  auto& path = plan->path;
  if (path.size() > 0) {
    const auto& last = path.back();
    AppendConnection(&path, robot, turn, free_space, last.AtEnd(), last.angle,
                     swath.StartPoint(), swath.GetInAngle(),
                     PathSectionType::TRANSIT);
  }
  const size_t start = path.size();
  path.AppendSwath(swath, robot.GetCruiseVel(), PathSectionType::SWATH);
  plan->swath_spans.push_back({index, start, path.size()});
}

/**
 * @brief Make one bounded recovery pass over reachable residual polygons.
 *
 * Infeasible approaches leave the patch in the final coverage report. Only
 * accepted strips enter the route, so resume indices remain stable.
 */
void RecoverGaps(CleaningPlan* plan, const F2CRobot& robot,
                 const CleaningOptions& options, pp::TurningBase& turn,
                 const FreeSpace& free_space, const F2CCells& centers) {
  F2CSwaths accepted;
  auto strips = GenerateGapSwaths(plan->coverage->uncovered, centers,
                                  robot.GetCovWidth(), options.min_gap_area);
  for (auto& strip : strips) {
    if (strip.Length() < 1e-6 ||
        !free_space.Segment(strip.StartPoint(), strip.EndPoint())) {
      continue;
    }
    const auto cursor = plan->path.back().AtEnd();
    strip.SetId(static_cast<int>(plan->swath_spans.size()));
    if (TryGapDirections(strip, cursor, [&](const F2CSwath& oriented) {
          try {
            AppendWorkStrip(plan, robot, turn, free_space, oriented,
                            plan->swath_spans.size());
            return true;
          } catch (const std::runtime_error&) {
            // SearchConnection fails before appending an infeasible approach.
            return false;
          }
        })) {
      accepted.emplace_back(strip);
    }
  }
  if (accepted.size() > 0) {
    plan->route.AddConnectedSwaths(F2CMultiPoint(), accepted);
    plan->supplemental_swaths = accepted.size();
    plan->coverage = EvaluateCoverage(plan->navigable_area, plan->path,
                                      robot.GetCovWidth());
  }
}

/**
 * @brief Cut a prefix from a copy of a polyline without moving later vertices.
 * @throws std::out_of_range When the entire strip has already been traversed.
 */
F2CSwath RemainingStrip(const F2CSwath& strip, double distance) {
  if (!std::isfinite(distance) || distance < 0.0) {
    throw std::invalid_argument("Invalid completed strip distance");
  }
  for (size_t i = 1; i < strip.NumPoints(); ++i) {
    const auto start = strip.GetPoint(i - 1);
    const auto end = strip.GetPoint(i);
    const double length = start.Distance(end);
    if (distance >= length) {
      distance -= length;
      continue;
    }
    F2CLineString suffix;
    suffix.AddPoint(start + (end - start) * (distance / length));
    for (size_t j = i; j < strip.NumPoints(); ++j) {
      suffix.AddPoint(strip.GetPoint(j));
    }
    F2CSwath remaining(strip);
    remaining.SetPath(suffix);
    return remaining;
  }
  throw std::out_of_range("Completed distance reaches or exceeds strip length");
}

/**
 * @brief Assemble initial and resumed missions under the same constraints.
 * @param[in] previous Null for a new mission. Resume rechecks current zones.
 * @param[in] origin Dock or current robot position, if specified.
 * @return An empty executable path on any mandatory planning failure.
 */
CleaningPlan BuildMission(const F2CRobot& robot, const F2CCells& field,
                          const CleaningOptions& options,
                          const CleaningPlan* previous, size_t first_strip,
                          const std::optional<F2CPoint>& origin, double heading,
                          double completed_distance = 0.0) {
  CleaningPlan plan;
  try {
    const auto& settings = options.planner_options;
    const double clearance = settings.robot_clearance;
    if (!std::isfinite(clearance) || clearance < 0.0 ||
        !std::isfinite(options.min_gap_area) || options.min_gap_area < 0.0) {
      throw std::invalid_argument("Invalid clearance or minimum gap area");
    }
    plan.navigable_area = ApplyExclusionZones(
        field, options.no_go_zones, options.mop_free_zones, options.is_mopping);
    if (plan.navigable_area.IsEmpty()) {
      throw std::runtime_error("Empty cleaning target after exclusions");
    }
    const auto centers = clearance > 0.0
                             ? plan.navigable_area.buffer(-clearance)
                             : plan.navigable_area;
    if (centers.IsEmpty()) {
      throw std::runtime_error("No space left after applying clearance");
    }
    const FreeSpace free_space(centers);
    auto turn = MakeTurnPlanner(settings);
    if (previous) {
      plan.route = previous->route;
      plan.route.SetField(plan.navigable_area);
    } else {
      plan.route = PlanCovRoute(robot, plan.navigable_area, settings);
    }

    if (!previous && options.enable_edge_clean) {
      const double inset = std::max(clearance, 0.5 * robot.GetWidth()) + 1e-5;
      const auto rings = plan.navigable_area.buffer(-inset);
      if (rings.IsEmpty()) {
        throw std::runtime_error("No feasible wall-following perimeter");
      }
      const double trim = settings.pp_alg == PPAlg::DIFF_DRIVE
                              ? 0.0 : robot.GetMinTurningRadius();
      const auto edge = ConnectRings(rings, robot, options.edge_step_size, trim,
                                     *turn, free_space);
      if (edge.size() == 0) {
        throw std::runtime_error("Empty perimeter path");
      }
      if (origin) {
        AppendConnection(&plan.path, robot, *turn, free_space, *origin, heading,
                         edge[0].point, edge[0].angle, PathSectionType::TRANSIT);
      }
      plan.path += edge;
    }

    size_t index = 0;
    for (const auto& group : plan.route.GetVectorSwaths()) {
      for (const auto& original : group) {
        if (index >= first_strip) {
          std::optional<F2CSwath> remaining;
          if (index == first_strip && completed_distance != 0.0) {
            remaining = RemainingStrip(original, completed_distance);
          }
          const auto& strip = remaining ? *remaining : original;
          if (plan.path.size() == 0 && origin) {
            AppendConnection(&plan.path, robot, *turn, free_space, *origin,
                             heading, strip.StartPoint(), strip.GetInAngle(),
                             PathSectionType::TRANSIT);
          }
          AppendWorkStrip(&plan, robot, *turn, free_space, strip, index);
        }
        ++index;
      }
    }
    if (previous && first_strip >= index) {
      throw std::out_of_range("Resume swath index is out of range");
    }
    if (plan.path.size() == 0) {
      throw std::runtime_error("Generated cleaning path is empty");
    }

    // A resumed suffix alone cannot establish what was already cleaned.
    const bool recover = !previous && options.enable_supplemental_pass;
    if (options.evaluate_coverage || options.enable_supplemental_pass) {
      plan.coverage = EvaluateCoverage(plan.navigable_area, plan.path,
                                       robot.GetCovWidth());
      if (recover && !plan.coverage->uncovered.IsEmpty()) {
        RecoverGaps(&plan, robot, options, *turn, free_space, centers);
      }
    }
    if (options.dock_point && options.return_to_dock) {
      const auto& last = plan.path.back();
      AppendConnection(&plan.path, robot, *turn, free_space, last.AtEnd(),
                       last.angle, *options.dock_point, options.dock_heading,
                       PathSectionType::DOCK);
    }
    if (!pp::detail::ValidPath(plan.path, robot, &free_space)) {
      throw std::runtime_error("Cleaning path violates geometry or clearance");
    }
    if (options.apply_velocity_profile) {
      ApplyTrapezoidalVelocityProfile(&plan.path, robot.GetCruiseVel(),
          options.turn_speed, options.max_accel, options.max_decel,
          options.max_angular_speed, options.max_lateral_accel);
    } else {
      ApplyCurvatureSpeedLimits(&plan.path, options.max_angular_speed,
                                options.max_lateral_accel);
    }
    plan.ok = true;
  } catch (const std::exception& error) {
    plan = CleaningPlan{};
    plan.error = error.what();
  }
  return plan;
}

}  // namespace

CleaningPlan PlanCleaningTask(const F2CRobot& robot, const F2CCells& field,
                              const CleaningOptions& options) {
  return BuildMission(robot, field, options, nullptr, 0, options.dock_point,
                      options.dock_heading);
}

CleaningPlan PlanResumeFromSwath(const F2CRobot& robot,
                                 const CleaningPlan& previous_plan,
                                 size_t next_swath_index,
                                 const F2CPoint& current_pose,
                                 double current_heading,
                                 const CleaningOptions& options) {
  return PlanResumeWithinSwath(robot, previous_plan, next_swath_index, 0.0,
                               current_pose, current_heading, options);
}

CleaningPlan PlanResumeWithinSwath(const F2CRobot& robot,
                                   const CleaningPlan& previous_plan,
                                   size_t swath_index, double completed_distance,
                                   const F2CPoint& current_pose,
                                   double current_heading,
                                   const CleaningOptions& options) {
  return BuildMission(robot, previous_plan.navigable_area, options,
                      &previous_plan, swath_index, current_pose,
                      current_heading, completed_distance);
}

}  // namespace autonomy::planning::planner::fields2cover
