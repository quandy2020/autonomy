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
 * @file room_planner.cpp
 * @brief Single-room sweeps and supplemental gap recovery.
 */

#include "autonomy/task/navigation/coverage/room_planner.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <utility>
#include <vector>

#include "autonomy/planning/planner/fields2cover/cleaning_planner.hpp"
#include "autonomy/planning/planner/fields2cover/path_planning/constrained_connection.hpp"
#include "autonomy/task/navigation/coverage/headland_generator.hpp"
#include "autonomy/task/navigation/coverage/map_connector.hpp"
#include "autonomy/task/navigation/coverage/path_generator.hpp"
#include "autonomy/task/navigation/coverage/planning_trace.hpp"
#include "autonomy/task/navigation/coverage/robot_params.hpp"
#include "autonomy/task/navigation/coverage/route_geometry.hpp"
#include "autonomy/task/navigation/coverage/serpentine_order.hpp"
#include "autonomy/task/navigation/coverage/swath_generator.hpp"
#include "autonomy/task/navigation/coverage/sweep_path.hpp"

namespace autonomy::task::coverage {

using f2c::pp::detail::FreeSpace;

RoomCoverage PlanRoom(const F2CCells& cells, const Configuration& config,
                      const proto::CoverageRequest& goal, bool headland,
                      double tool_width) {
  RoomCoverage output;
  if (cells.IsEmpty() || cells.Area() < 1e-3) {
    return output;
  }
  HeadlandGenerator headlands(config);
  proto::HeadlandMode band_mode = goal.headland_mode();
  if (Unknown(band_mode.mode())) {
    band_mode.set_mode("CONSTANT");
  }
  if (!band_mode.has_width()) {
    band_mode.set_width(config.headland_width);
  }
  // The request wins over the configuration so the panel can change the ring
  // count per run. One ring needs a band exactly as wide as a pass, otherwise
  // the core starts too far in and leaves a strip beside the wall loop.
  const unsigned headland_passes = goal.has_headland_passes()
                                       ? goal.headland_passes()
                                       : config.headland_passes;
  if (headland_passes > 0) {
    band_mode.set_width(static_cast<double>(headland_passes) *
                        config.operation_width);
  }
  // Map regions are segmented on the complete free space.  A headland band
  // then covers the wall edge while the interior is swept separately.  This
  // is what keeps a narrow doorway or a wall-adjacent strip from becoming a
  // permanent grey hole in the coverage display.
  const bool use_band = headland;
  // The room boundary still contains the strip between the robot clearance and
  // the obstacle cells.  Drawing the outermost pass on that boundary puts the
  // footprint inside the costmap's inflation layer, where the controller stops
  // with "robot in obstacle".  Inset the work area by half the robot width so
  // the wall pass keeps a real gap from the walls.
  F2CCells work = cells;
  const double wall_margin =
      std::max({0.25, config.robot_radius, 0.5 * config.robot_width});
  {
    proto::HeadlandMode margin_mode = band_mode;
    margin_mode.set_mode("CONSTANT");
    margin_mode.set_width(wall_margin);
    try {
      auto inset = headlands.GenerateHeadlands(cells, margin_mode);
      if (!inset.IsEmpty() && inset.Area() > 1e-3) {
        work = std::move(inset);
      }
    } catch (const std::exception&) {
    }
  }
  if (PlanningTraceEnabled()) {
    const auto cell_bounds = cells.GetEnvelope();
    const auto work_bounds = work.GetEnvelope();
    TracePlan(
        "plan: cells x[%.2f,%.2f] work x[%.2f,%.2f] area %.2f -> %.2f "
        "margin %.2f band %.2f\n",
        cell_bounds.MinX, cell_bounds.MaxX, work_bounds.MinX, work_bounds.MaxX,
        cells.Area(), work.Area(), wall_margin, band_mode.width());
  }
  // This shared geometry is read-only. Insetting replaces the handle.
  F2CCells core = work;
  bool band = false;
  if (use_band) {
    try {
      core = headlands.GenerateHeadlands(work, band_mode);
      band = !core.IsEmpty() && core.Area() > 1e-3;
    } catch (const std::exception& error) {
      TracePlan("headland inset failed: %s\n", error.what());
      core = work;
      band = false;
      // A room too narrow for the configured band still needs a wall pass
      // that is not drawn on the wall itself: retry with a half-swath inset
      // so the perimeter keeps a little clearance from the obstacle cells.
      proto::HeadlandMode thin = band_mode;
      thin.set_width(std::max(0.05, 0.5 * config.operation_width));
      try {
        auto thin_core = headlands.GenerateHeadlands(work, thin);
        if (!thin_core.IsEmpty() && thin_core.Area() > 1e-3) {
          core = thin_core;
          band = true;
        }
      } catch (const std::exception&) {
      }
    }
  }

  SwathGenerator swath_generator(config);
  auto grouped = core.IsEmpty() ? F2CSwathsByCells()
                                : swath_generator.GenerateSwathsByCells(
                                      core, goal.swath_mode(), tool_width);
  auto& ordered = output.swaths;
  F2CPath path;
  SweepTurns turns;

  // The wall loop is generated first: where it ends decides which edge row the
  // interior serpentine starts on, so the two pieces meet beside each other and
  // no stroke has to cross the room.
  F2CPath band_path;
  F2CPath band_ring;
  if (band) {
    PathGenerator path_generator(config);
    const FreeSpace ring_space(work);
    F2CPoint near(0.0, 0.0);
    if (!core.IsEmpty()) {
      const auto border = core.GetCellBorder(0);
      if (border.size() > 0) near = border[0];
    }
    try {
      for (const auto& band_cells : headlands.GenerateHeadlandSwaths(
               work, config.operation_width, band_mode,
               static_cast<int>(headland_passes))) {
        // Keep the small-ring heuristic only for automatic pass counts.
        if (headland_passes == 0 && band_cells.Area() < 3.0) continue;
        try {
          const auto entry = band_path.size() ? band_path.AtEnd() : near;
          auto loop = path_generator.GeneratePerimeter(band_cells, work, entry,
                                                       goal.path_mode());
          if (loop.size() <= 1) {
            throw RequestException("Wall ring has no executable path");
          }
          if (band_path.size() > 1) {
            // Compute the connector before changing the validated prefix.
            auto link =
                BuildRoomLink(band_path.AtEnd(), band_path.back().angle,
                              loop.AtStart(), loop[0].angle, config.turn_speed);
            for (const auto& state : link) {
              if (!ring_space.Segment(state.point, state.AtEnd())) {
                throw RequestException(
                    "Wall-ring connector crosses the work boundary");
              }
            }
            band_path += link;
          }
          band_path += loop;
          band_ring = std::move(loop);
        } catch (const std::exception& error) {
          // A disconnected inner ring must not discard earlier wall passes.
          if (output.perimeter_warning.empty())
            output.perimeter_warning = error.what();
        }
      }
    } catch (const std::exception& error) {
      output.perimeter_warning = error.what();
    }
  }
  const bool perimeter = band_path.size() > 1;
  // Walk along the wall ring towards the sweep start instead of cutting across
  // the room: the operator sees the loop turn into the serpentine at a corner.
  const auto ring_walk = [&](F2CPath& out, const F2CPoint& from,
                             const F2CPoint& target) {
    if (band_ring.size() < 3) {
      return;
    }
    std::size_t best = 0;
    double best_distance = std::numeric_limits<double>::max();
    for (std::size_t i = 0; i < band_ring.size(); ++i) {
      const double distance = band_ring[i].point.Distance(target);
      if (distance < best_distance) {
        best_distance = distance;
        best = i;
      }
    }
    // Either way round the ring reaches the same corner; take the shorter arc
    // so the loop never doubles back on itself.
    double forward = 0.0;
    for (std::size_t i = 1; i <= best; ++i) {
      forward += band_ring[i - 1].point.Distance(band_ring[i].point);
    }
    double backward = 0.0;
    for (std::size_t i = band_ring.size() - 1; i > best; --i) {
      backward += band_ring[i].point.Distance(band_ring[i - 1].point);
    }
    F2CPoint previous = from;
    const auto append = [&](const F2CPoint& point) {
      if (previous.Distance(point) < 1e-6) {
        return;
      }
      out.AddState(previous, (point - previous).GetAngleFromPoint(),
                   previous.Distance(point), f2c::types::PathDirection::FORWARD,
                   f2c::types::PathSectionType::TURN, config.cruise_speed);
      previous = point;
    };
    if (forward <= backward) {
      for (std::size_t i = 0; i <= best; ++i) {
        append(band_ring[i].point);
      }
    } else {
      for (std::size_t i = band_ring.size() - 1; i + 1 > best; --i) {
        append(band_ring[i].point);
      }
      append(band_ring[best].point);
    }
  };

  if (grouped.SizeTotal() > 0) {
    const F2CPoint anchor =
        perimeter ? band_path.AtEnd() : grouped.GetSwath(0).StartPoint();
    ordered = OrderSerpentineRows(grouped, anchor);
    // U-turns at the row ends bulge half a row into the wall band, so the
    // collision check uses the room rather than the inner core.
    path = BuildSweepPath(ordered, work, config.cruise_speed, turns);
    if (path.size() < 2) {
      path = F2CPath();
      ordered = F2CSwaths();
    }
  }
  if (!perimeter && path.size() < 2) {
    return output;
  }

  F2CPath total;
  if (perimeter) {
    if (std::getenv("COV_DUMP_BAND") != nullptr) {
      for (const auto& state : band_path) {
        TracePlan("BAND %.3f %.3f %.3f\n", state.point.GetX(),
                  state.point.GetY(), state.len);
      }
    }
    total += band_path;
    if (path.size() > 1) {
      ring_walk(total, total.AtEnd(), path.AtStart());
      total += BuildRoomLink(total.AtEnd(), total.back().angle, path.AtStart(),
                             path[0].angle, config.turn_speed);
      total += path;
    }
  } else {
    total += path;
  }
  output.path = SmoothCorners(total, std::max(0.20, config.robot_radius * 0.6),
                              config.turn_point_distance, config.turn_speed);
  // Rounding a detour can cut back through the obstacle it just avoided.
  if (turns.detours > 0) {
    const FreeSpace space(work);
    const auto traversable = [&](const F2CPath& candidate) {
      return std::all_of(candidate.begin(), candidate.end(),
                         [&](const auto& state) {
                           return space.Segment(state.point, state.AtEnd());
                         });
    };
    if (!traversable(output.path)) {
      if (!traversable(total)) {
        throw RequestException("Room detour crosses the work boundary");
      }
      output.path = std::move(total);
    }
  }
  output.arc_turns = turns.arcs;
  output.pivot_turns = turns.pivots;
  output.link_turns = turns.detours;
  if (turns.pivots > 0) {
    TracePlan("room sweep: %d arc turns, %d in-place turns\n", turns.arcs,
              turns.pivots);
  }
  return output;
}

RoomCoverage PlanRoomRecovery(const RoomCoverage& primary,
                              const F2CCells& uncovered,
                              const F2CCells& centers,
                              const MapConnector& connector,
                              const Configuration& config,
                              const proto::CoverageRequest& goal,
                              double tool_width, const CancelChecker& cancel) {
  RoomCoverage suffix;
  const double min_area = goal.has_min_gap_area() ? goal.min_gap_area() : 0.01;
  auto strips =
      f2c::GenerateGapSwaths(uncovered, centers, tool_width, min_area);
  if (strips.size() == 0) {
    return suffix;
  }
  RobotParams params(config);
  auto& robot = params.GetRobot();
  robot.SetCovWidth(tool_width);
  auto turn = PathGenerator(config).CreateCurve(goal.path_mode());
  const FreeSpace free_space(centers);
  const auto traversable = [&](const F2CPoint& from, const F2CPoint& to) {
    return connector.SegmentFree({from.GetX(), from.GetY()},
                                 {to.GetX(), to.GetY()});
  };
  for (auto& strip : strips) {
    CheckCanceled(cancel);
    if (strip.Length() < 1e-6 ||
        !free_space.Segment(strip.StartPoint(), strip.EndPoint()) ||
        !traversable(strip.StartPoint(), strip.EndPoint())) {
      continue;
    }
    const auto& previous = suffix.path.size() ? suffix.path : primary.path;
    const auto cursor = previous.AtEnd();
    const double heading = previous.back().angle;
    // Optional work permits direct steering only, with no detour search.
    f2c::TryGapDirections(strip, cursor, [&](F2CSwath& oriented) {
      F2CPath candidate;
      if (cursor.Distance(oriented.StartPoint()) > 1e-8 ||
          F2CPoint::GetAngleDiffAbs(heading, oriented.GetInAngle()) > 1e-8) {
        candidate =
            turn->CreateTurn(robot, cursor, heading, oriented.StartPoint(),
                             oriented.GetInAngle());
        if (candidate.size() == 0 ||
            cursor.Distance(candidate[0].point) > 1e-6 ||
            candidate.AtEnd().Distance(oriented.StartPoint()) > 1e-6 ||
            F2CPoint::GetAngleDiffAbs(candidate[0].angle, heading) > 1e-4 ||
            F2CPoint::GetAngleDiffAbs(candidate.back().angle,
                                      oriented.GetInAngle()) > 1e-4) {
          return false;
        }
      }
      candidate.AppendSwath(oriented, config.cruise_speed);
      if (!f2c::pp::detail::ValidPath(candidate, robot, &free_space)) {
        return false;
      }
      for (const auto& state : candidate) {
        if (!traversable(state.point, state.AtEnd())) return false;
      }
      oriented.SetId(
          static_cast<int>(primary.swaths.size() + suffix.swaths.size()));
      suffix.path += candidate;
      suffix.swaths.emplace_back(oriented);
      return true;
    });
  }
  return suffix;
}

}  // namespace autonomy::task::coverage
