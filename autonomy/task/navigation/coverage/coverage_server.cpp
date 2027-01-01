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
 * @file coverage_server.cpp
 * @brief Native complete-coverage coverage server implementation.
 */

#include "autonomy/task/navigation/coverage/coverage_server.hpp"

#include "autonomy/task/navigation/coverage/map_planner.hpp"
#include "autonomy/task/navigation/coverage/sweep_path.hpp"

#include <boost/geometry.hpp>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <utility>
#include <vector>

#include "autonomy/planning/planner/fields2cover/cleaning_planner.hpp"
#include "autonomy/planning/planner/fields2cover/path_planning/constrained_connection.hpp"

namespace autonomy::task::coverage {
namespace {

void Validate(const F2CCells& cells) {
  using BPoint = boost::geometry::model::d2::point_xy<double>;
  using BPolygon = boost::geometry::model::polygon<BPoint>;
  if (cells.IsEmpty() || cells.Area() < 1e-6)
    throw RequestException("Empty field");
  size_t count = 0;
  for (const auto& cell : cells) {
    for (const auto& ring : cell)
      for (const auto& p : ring) {
        if (!std::isfinite(p.GetX()) || !std::isfinite(p.GetY()))
          throw RequestException("Nonfinite coordinate");
        if (++count > 4096)
          throw RequestException("Field has more than 4096 vertices");
      }
    BPolygon polygon;
    boost::geometry::read_wkt(cell.ExportToWkt(), polygon);
    boost::geometry::correct(polygon);
    std::string reason;
    if (!boost::geometry::is_valid(polygon, reason))
      throw RequestException("Invalid field topology: " + reason);
  }
}

F2CSwaths Flatten(const F2CRoute& route) {
  F2CSwaths result;
  for (const auto& group : route.GetVectorSwaths()) result.Append(group);
  return result;
}

}  // namespace
CoverageServer::CoverageServer(Configuration c) : config_(std::move(c)) {
  RobotParams validate(config_);
}

ComputeAction::Result CoverageServer::Compute(
    const proto::CoverageRequest& goal, const CancelChecker& cancel,
    const Progress& feedback) const {
  const auto began = std::chrono::steady_clock::now();
  ComputeAction::Result result;
  auto stage = [&](const std::string& name, double progress) {
    CheckCanceled(cancel);
    if (feedback) feedback(name, progress);
  };
  try {
    if (goal.enable_supplemental_pass() &&
        (!goal.generate_regions() || !goal.has_map())) {
      throw RequestException("Supplemental passes require occupancy-map regions");
    }
    if (goal.has_min_gap_area() &&
        (!std::isfinite(goal.min_gap_area()) || goal.min_gap_area() < 0.0)) {
      throw RequestException("min_gap_area must be finite and nonnegative");
    }
    Configuration effective = config_;
    if (goal.has_robot_radius()) {
      if (!std::isfinite(goal.robot_radius()) || goal.robot_radius() <= 0.0)
        throw RequestException("robot_radius must be a positive metre value");
      effective.robot_radius = goal.robot_radius();
      effective.operation_width = 2.0 * goal.robot_radius();
      RobotParams validate(effective);
    }
    const double tool_width = effective.operation_width;
    if (goal.has_swath_spacing()) {
      if (!std::isfinite(goal.swath_spacing()) ||
          goal.swath_spacing() <= 0.0) {
        throw RequestException(
            "swath_spacing must be a positive metre value");
      }
      effective.operation_width = goal.swath_spacing();
      RobotParams validate(effective);
    }
    const bool headland =
        Enabled(goal.has_generate_headland(), goal.generate_headland());
    const bool route_enabled =
        Enabled(goal.has_generate_route(), goal.generate_route());
    const bool path_enabled =
        Enabled(goal.has_generate_path(), goal.generate_path());
    const bool cartesian = goal.has_coordinates_in_cartesian_frame()
                               ? goal.coordinates_in_cartesian_frame()
                               : effective.cartesian;
    if (path_enabled && !route_enabled)
      throw RequestException("generate_path requires generate_route");
    if (goal.generate_headland_swaths() && (!headland || !path_enabled))
      throw RequestException(
          "Headland swaths require the complete headland/route/path pipeline");
    if (goal.rows().empty() && !Unknown(goal.row_swath_mode().mode()))
      throw RequestException("Row mode requires annotated rows");
    if (goal.use_start_pose() &&
        (!route_enabled ||
         Upper(RouteGenerator(effective).Resolve(goal.route_mode()).mode()) !=
             "TSP"))
      throw RequestException("start_pose requires TSP route mode");
    stage("field", 0.0);
    F2CField master;
    std::string frame = goal.frame_id().empty() ? "map" : goal.frame_id();
    if (goal.use_gml_file()) {
      if (goal.gml_field().empty())
        throw RequestException("Missing GML filename");
      master = f2c::Parser::ImportFieldGml(goal.gml_field(), true);
      if (!master.GetCRS().empty()) frame = master.GetCRS();
    } else {
      if (goal.polygons().empty())
        throw RequestException("Missing field polygon");
      F2CCell cell;
      int outer_sign = 0;
      for (std::size_t ring_index = 0; ring_index < goal.polygons_size();
           ++ring_index) {
        const auto& polygon = goal.polygons(static_cast<int>(ring_index));
        if (polygon.coordinates_size() < 3)
          throw RequestException("Ring needs at least three vertices");
        std::vector<std::pair<double, double>> points;
        points.reserve(static_cast<std::size_t>(polygon.coordinates_size()));
        for (const auto& p : polygon.coordinates()) {
          if (!std::isfinite(p.axis1()) || !std::isfinite(p.axis2()))
            throw RequestException("Nonfinite coordinate");
          points.emplace_back(p.axis1(), p.axis2());
        }
        // The first ring is the work area, every later ring is an obstacle.
        // Boost only treats a ring as a hole when it winds opposite to the
        // outer one, and the operator draws rings in arbitrary direction.
        double twice_area = 0.0;
        for (std::size_t i = 0; i + 1 < points.size(); ++i) {
          twice_area += points[i].first * points[i + 1].second -
                        points[i + 1].first * points[i].second;
        }
        twice_area += points.back().first * points.front().second -
                      points.front().first * points.back().second;
        const int sign = twice_area >= 0.0 ? 1 : -1;
        if (ring_index == 0) {
          outer_sign = sign;
        } else if (sign == outer_sign) {
          std::reverse(points.begin(), points.end());
        }
        F2CLinearRing ring;
        for (const auto& point : points) {
          ring.AddPoint(point.first, point.second);
        }
        ring.CloseRing();
        cell.AddRing(ring);
      }
      Validate(F2CCells(cell));
      master = F2CField(F2CCells(cell));
      master.SetCRS(frame);
    }
    if (!cartesian) {
      if (master.GetCRS() != "EPSG:4326" && master.GetCRS() != "EPSG:4258")
        throw RequestException("GPS requests require EPSG:4326 or EPSG:4258");
      f2c::Transform::TransformToUTM(master);
    }
    const auto& field = master.GetField();
    Validate(field);
    // A map-driven request plans every room on its own: one global plan over
    // the bounding rectangle has to cross walls and its turn connections are
    // frequently infeasible. Per-room plans are stitched afterwards.
    if (goal.generate_regions() && goal.has_map()) {
      result = PlanMapRegions(effective, tool_width, goal, master, field,
                              frame, cancel, stage);
      stage("complete", 1.0);
      result.set_error_code(proto::NONE);
      result.set_planning_time(
          std::chrono::duration<double>(std::chrono::steady_clock::now() - began)
              .count());
      return result;
    }
    stage("headland", 0.1);
    HeadlandGenerator hg(effective);
    // Borrow unchanged geometry. Only operations that alter cell boundaries
    // need their own storage, which must outlive route and path generation.
    std::optional<F2CCells> inset;
    std::optional<F2CCells> decomposition;
    std::optional<F2CCells> corridors;
    if (headland) {
      inset.emplace(hg.GenerateHeadlands(field, goal.headland_mode()));
    }
    const auto& interior = inset ? *inset : field;
    if (goal.generate_decomp()) {
      stage("decomposition", 0.2);
      decomposition.emplace(
          DecompGenerator(effective).Decompose(interior, goal.decomp_mode()));
      if (headland) {
        const double width = goal.route_headland_width() > 0
                                 ? goal.route_headland_width()
                                 : effective.operation_width;
        corridors.emplace(
            hg.GenerateHeadlandsBetweenCells(*decomposition, width));
      }
    }
    const auto& blocks = decomposition ? *decomposition : interior;
    const auto& work = corridors ? *corridors : blocks;
    if (&work != &field) Validate(work);
    // Annotated rows are clipped against the original field, including its
    // holes.
    const bool annotated = !goal.rows().empty();
    const auto& core = annotated ? field : interior;
    const auto& travel = annotated ? field : blocks;
    const auto& swath_cells = annotated ? field : work;
    stage("swaths", 0.3);
    F2CSwathsByCells grouped;
    if (annotated) {
      if (goal.generate_decomp() || !cartesian)
        throw RequestException(
            "Annotated row input currently requires one Cartesian field");
      auto rows = GenerateRowSwaths(goal, master.GetRefPoint());
      F2CSwaths clipped;
      for (const auto& row : rows) {
        for (const auto& line : field.GetLinesInside(row.GetPath()))
          if (line.size() >= 2 && line.Length() > 1e-8)
            clipped.emplace_back(line.Clone(), row.GetWidth(), row.GetId());
      }
      grouped.emplace_back(clipped);
    } else
      grouped = SwathGenerator(effective).GenerateSwathsByCells(
          swath_cells, goal.swath_mode(), tool_width);
    const auto swath_count = grouped.SizeTotal();
    if (swath_count == 0 || swath_count > 1000)
      throw RequestException("Coverage needs 1..1000 swaths");
    F2CSwaths swaths;
    if (!route_enabled) {
      for (const auto& group : grouped) swaths.Append(group);
    }
    F2CPath path;
    F2CRoute route;
    if (route_enabled) {
      stage("route", 0.55);
      std::optional<F2CPoint> start;
      if (goal.use_start_pose()) {
        F2CPoint p(goal.start_pose().axis1(), goal.start_pose().axis2());
        if (!cartesian)
          p = f2c::Transform::transform(p, master.GetPrevCRS(),
                                        master.GetCRS());
        start = p - master.GetRefPoint();
        if (!field.IsPointIn(*start))
          throw RequestException("start_pose must lie in traversable field");
      }
      route = RouteGenerator(effective).GenerateRoute(
          travel, swath_cells, grouped, goal.route_mode(), start);
      route.SetField(field);
      swaths = Flatten(route);
      if (swaths.size() != swath_count)
        throw std::runtime_error("Route lost generated swaths");
      if (path_enabled) {
        stage("path", 0.7);
        PathGenerator pp(effective);
        try {
          path = pp.GeneratePath(route, goal.path_mode());
        } catch (const std::exception& error) {
          // Household rooms are tighter than the bounded-curvature turn
          // planner assumes: a Dubins join between two passes can run out of
          // search space.  Fall back to the sweep builder, which rounds the
          // U-turns where it can and pivots in place where the walls leave no
          // room.
          SweepTurns turns;
          RobotParams fallback_robot(effective);
          auto fallback_turn = pp.CreateCurve(goal.path_mode());
          path =
              BuildSweepPath(swaths, core, effective.cruise_speed, turns,
                             &fallback_robot.GetRobot(), fallback_turn.get());
          if (path.size() < 2) {
            throw;
          }
          result.add_warnings(
              std::string("bounded-curvature join fell back to sweep turns: ") +
              error.what());
        }
        if (goal.generate_headland_swaths()) {
          stage("headland_swaths", 0.8);
          F2CPath perimeter;
          if (goal.headland_full_coverage()) {
            for (const auto& ring : hg.GenerateHeadlandSwaths(
                     field, effective.operation_width, goal.headland_mode(),
                     static_cast<int>(effective.headland_passes))) {
              auto next = pp.GeneratePerimeter(ring, field, path.AtStart(), goal.path_mode());
              if (perimeter.size() > 0 && next.size() > 0) {
                RobotParams ring_robot(effective);
                auto ring_turn = pp.CreateCurve(goal.path_mode());
                perimeter += f2c::pp::PathPlanning::PlanPathForConnection(
                    ring_robot.GetRobot(), perimeter.AtEnd(), perimeter.back().angle,
                    F2CMultiPoint(), next.AtStart(), next[0].angle, *ring_turn, &field);
              }
              perimeter += next;
            }
          } else
            perimeter = pp.GeneratePerimeter(core, field, path.AtStart(),
                                             goal.path_mode());
          RobotParams params(effective);
          auto turn = pp.CreateCurve(goal.path_mode());
          auto connection = [&](const F2CPath& a, const F2CPath& b) {
            return f2c::pp::PathPlanning::PlanPathForConnection(
                params.GetRobot(), a.AtEnd(), a.back().angle, F2CMultiPoint(),
                b.AtStart(), b[0].angle, *turn, &field);
          };
          F2CPath combined;
          if (goal.headland_first()) {
            combined = perimeter;
            combined += connection(perimeter, path);
            combined += path;
          } else {
            combined = path;
            combined += connection(path, perimeter);
            combined += perimeter;
          }
          path = std::move(combined);
        }
        stage("validation", 0.9);
        RobotParams robot(effective);
        f2c::pp::detail::FreeSpace free(field);
        if (!f2c::pp::detail::ValidPath(path, robot.GetRobot(), &free)) {
          for (size_t i = 0; i < path.size(); ++i) {
            F2CPath pair;
            pair.AddState(path[i]);
            if (i + 1 < path.size()) pair.AddState(path[i + 1]);
            if (!f2c::pp::detail::ValidPath(pair, robot.GetRobot(), &free)) {
              if (i + 1 < path.size()) {
              }
            }
            if (!f2c::pp::detail::ValidPath(pair, robot.GetRobot(), &free))
              throw std::runtime_error(
                  "Final path constraint failure at state " +
                  std::to_string(i) + ": " + pair.SerializePath(9));
          }
          throw std::runtime_error(
              "Final path violates field, hole, join or curvature constraints");
        }
        for (const auto& state : path)
          if (!std::isfinite(state.velocity) || state.velocity < 0)
            throw std::runtime_error("Invalid path velocity");
        ApplyMotionLimits(path, effective);
        ExportPath(path, master, frame, cartesian, effective.turn_point_distance,
                   result);
        const double task_time = path.GetTaskTime();
        result.set_task_time(std::isfinite(task_time) ? task_time : 0);
      }
    }
    ExportSwaths(swaths, master, frame, cartesian, route_enabled,
                 *result.mutable_coverage_path());
    result.set_core_coverage(
        f2c::obj::FieldCoverage().ComputeCost(core, swaths));
    result.set_field_wkt((field + master.GetRefPoint()).ExportToWkt());
    if (&core == &field) {
      result.set_core_wkt(result.field_wkt());
    } else {
      result.set_core_wkt((core + master.GetRefPoint()).ExportToWkt());
    }
    if (!cartesian)
      result.add_warnings(
          "GPS output poses use geographic units; execution requires a "
          "Cartesian request");
    if (goal.generate_regions()) {
      ExportGridRegions(goal, master, field, swaths, path, result);
    }
    stage("complete", 1.0);
    result.set_error_code(proto::NONE);
  } catch (const CanceledException& e) {
    result.Clear();
    result.set_error_code(proto::CANCELED);
    result.set_error_msg(e.what());
  } catch (const CoverageException& e) {
    result.Clear();
    result.set_error_code(proto::INVALID_MODE_SET);
    result.set_error_msg(e.what());
  } catch (const std::invalid_argument& e) {
    result.Clear();
    result.set_error_code(proto::INVALID_REQUEST);
    result.set_error_msg(e.what());
  } catch (const std::exception& e) {
    result.Clear();
    result.set_error_code(proto::INTERNAL_F2C_ERROR);
    result.set_error_msg(e.what());
  }
  result.set_planning_time(
      std::chrono::duration<double>(std::chrono::steady_clock::now() - began)
          .count());
  return result;
}
}  // namespace autonomy::task::coverage
