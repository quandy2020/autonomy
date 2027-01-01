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
 * @file map_planner.cpp
 * @brief Room ordering, recovery validation and inter-room transfers.
 */

#include "autonomy/task/navigation/coverage/map_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

#include "autonomy/planning/planner/fields2cover/cleaning_planner.hpp"
#include "autonomy/task/navigation/coverage/coverage_export.hpp"
#include "autonomy/task/navigation/coverage/map_connector.hpp"
#include "autonomy/task/navigation/coverage/obstacle_overlay.hpp"
#include "autonomy/task/navigation/coverage/region_orderer.hpp"
#include "autonomy/task/navigation/coverage/region_segmenter.hpp"
#include "autonomy/task/navigation/coverage/room_planner.hpp"

namespace autonomy::task::coverage {

ComputeAction::Result PlanMapRegions(
    const Configuration& config, double tool_width,
    const proto::CoverageRequest& goal, const F2CField& master,
    const F2CCells& field, const std::string& frame,
    const CancelChecker& cancel, const Progress& stage) {
  ComputeAction::Result result;
  const bool headland =
      Enabled(goal.has_generate_headland(), goal.generate_headland());
  const double radius =
      goal.has_robot_radius() ? goal.robot_radius() : config.robot_radius;
  MapConnector::Options connector_options;
  if (goal.map().occupied_threshold() > 0) {
    connector_options.occupied_threshold = goal.map().occupied_threshold();
  }
  connector_options.clearance = std::max(0.0, radius);
  // Operator-drawn obstacles exist only as polygons; stamp them into the grid
  // so the split, the A* links and the swaths all avoid them.
  const auto overlay = BuildObstacleOverlay(goal);
  const auto& effective_map = overlay ? *overlay : goal.map();
  const MapConnector connector(effective_map, connector_options);
  if (!connector.Valid()) {
    throw RequestException("Occupancy map has no traversable free space");
  }
  RegionSegmenter::MapOptions map_options;
  // Keep the room cores separated by the robot clearance, then extend each
  // label over the wall strip in MapSplit.  PlanRoom turns that strip into a
  // headland band.
  map_options.clearance = std::max(0.0, radius);
  std::vector<F2CCells> rooms =
      RegionSegmenter::MapSplit(effective_map, map_options);
  if (rooms.empty()) {
    throw RequestException("Map split found no rooms");
  }

  // One anchor per room: the traversable cell closest to the room centroid.
  // Room-to-room costs are navigable distances between anchors, so the tour
  // never assumes a straight line through a wall.
  std::vector<std::pair<double, double>> anchors;
  anchors.reserve(rooms.size());
  for (const auto& cells : rooms) {
    double sum_x = 0.0;
    double sum_y = 0.0;
    int count = 0;
    if (!cells.IsEmpty()) {
      for (const auto& point : cells.GetCellBorder(0)) {
        sum_x += point.GetX();
        sum_y += point.GetY();
        ++count;
      }
    }
    const std::pair<double, double> centroid{count > 0 ? sum_x / count : 0.0,
                                             count > 0 ? sum_y / count : 0.0};
    anchors.push_back(connector.NearestFree(centroid));
  }

  const bool have_start = goal.has_robot_pose();
  auto start = anchors.front();
  if (have_start) {
    start = {goal.robot_pose().axis1(), goal.robot_pose().axis2()};
    if (!connector.SegmentFree(start, start)) {
      throw RequestException("Robot start pose violates map clearance");
    }
  }
  const double kUnreachable = std::numeric_limits<double>::max() / 4.0;
  std::vector<std::vector<double>> costs(
      rooms.size(), std::vector<double>(rooms.size(), kUnreachable));
  std::vector<double> from_start(rooms.size(), kUnreachable);
  // This raster uses symmetric step costs and corner checks. Only flood
  // toward unfilled entries. Directed caller-supplied matrices remain intact.
  {
    std::vector<double> workspace;
    std::vector<std::pair<double, double>> targets;
    targets.reserve(anchors.size());
    for (std::size_t from = 0; from < anchors.size(); ++from) {
      CheckCanceled(cancel);
      costs[from][from] = 0.0;
      if (from + 1 == anchors.size()) break;
      targets.assign(anchors.begin() + from + 1, anchors.end());
      const auto row =
          connector.Distances(anchors[from], targets, &workspace, cancel);
      for (std::size_t offset = 0; offset < row.size(); ++offset) {
        const auto to = from + 1 + offset;
        costs[from][to] = costs[to][from] = row[offset];
      }
    }
    if (have_start) {
      const auto match = std::find(anchors.begin(), anchors.end(), start);
      if (match != anchors.end()) {
        from_start = costs[static_cast<std::size_t>(match - anchors.begin())];
      } else {
        from_start = connector.Distances(start, anchors, &workspace, cancel);
      }
    } else {
      from_start[0] = 0.0;
    }
  }

  // Rooms are grouped by navigable connectivity. Only the group reachable
  // from the robot takes part in the tour; sealed rooms are still reported
  // as uncovered so the operator can see what is left behind a wall.
  std::vector<int> group(rooms.size(), -1);
  int groups = 0;
  for (std::size_t seed = 0; seed < rooms.size(); ++seed) {
    if (group[seed] >= 0) {
      continue;
    }
    std::vector<std::size_t> stack{seed};
    group[seed] = groups;
    while (!stack.empty()) {
      const std::size_t index = stack.back();
      stack.pop_back();
      for (std::size_t other = 0; other < rooms.size(); ++other) {
        if (group[other] < 0 && costs[index][other] < kUnreachable) {
          group[other] = groups;
          stack.push_back(other);
        }
      }
    }
    ++groups;
  }
  int active_group = group.front();
  if (have_start) {
    double best = kUnreachable;
    for (std::size_t index = 0; index < rooms.size(); ++index) {
      if (from_start[index] < best) {
        best = from_start[index];
        active_group = group[index];
      }
    }
  }

  std::vector<std::size_t> visit;
  if (active_group < 0) {
    for (std::size_t index = 0; index < rooms.size(); ++index) {
      visit.push_back(index);
    }
  } else {
    std::vector<std::size_t> active;
    std::vector<std::size_t> sealed;
    for (std::size_t index = 0; index < rooms.size(); ++index) {
      (group[index] == active_group ? active : sealed).push_back(index);
    }
    std::vector<std::vector<double>> local(
        active.size(), std::vector<double>(active.size(), 0.0));
    std::vector<double> local_start(active.size(), 0.0);
    for (std::size_t from = 0; from < active.size(); ++from) {
      for (std::size_t to = 0; to < active.size(); ++to) {
        local[from][to] = costs[active[from]][active[to]];
      }
      local_start[from] = have_start ? from_start[active[from]]
                                     : (active[from] == 0 ? 0.0 : kUnreachable);
    }
    const auto ordered = RegionOrderer::Order(local, local_start);
    if (ordered.order.size() != active.size()) {
      throw RequestException("Cannot order all reachable map regions");
    }
    for (const std::size_t index : ordered.order) {
      visit.push_back(active[index]);
    }
    if (!sealed.empty()) {
      result.add_warnings(std::to_string(sealed.size()) + " of " +
                          std::to_string(rooms.size()) +
                          " room(s) are sealed off from the robot; open a door "
                          "to include them in the tour");
    }
    for (const std::size_t index : sealed) {
      visit.push_back(index);
    }
  }

  NavPath* nav = result.mutable_nav_path();
  nav->mutable_header()->set_frame_id(frame);
  auto* components = result.mutable_coverage_path();
  components->set_frame_id(frame);
  components->set_contains_turns(true);
  components->set_swaths_ordered(true);

  // Preserve the same ordering for execution states, sampled poses and
  // per-pose speeds. A transfer ends at the next room's first pose.
  // Consume temporary messages after retaining the per-region copy.
  const auto append_path = [&](ComputeAction::Result& part,
                               bool omit_last_pose) {
    auto& path = *part.mutable_nav_path();
    auto& source = *part.mutable_coverage_path();
    const int count = path.poses_size() - (omit_last_pose ? 1 : 0);
    if (count < 0 || source.velocities_size() != path.poses_size() ||
        source.is_backward_size() != path.poses_size()) {
      throw RequestException("Inconsistent coverage path sample metadata");
    }
    ReservePathCapacity(result, source.states_size(), count);
    for (int i = 0; i < source.states_size(); ++i) {
      components->add_states()->Swap(source.mutable_states(i));
    }
    for (int i = 0; i < count; ++i) {
      nav->add_poses()->Swap(path.mutable_poses(i));
      components->add_velocities(source.velocities(i));
      components->add_is_backward(source.is_backward(i));
    }
  };

  double weighted_coverage = 0.0;
  double total_area = 0.0;
  double travel = 0.0;
  double task_time = 0.0;
  std::pair<double, double> cursor = start;
  bool have_cursor = have_start;
  int index = 0;
  int connected = 0;
  int arc_turns = 0;
  int pivot_turns = 0;
  int link_turns = 0;
  int planned = 0;
  MapConnector::SearchWorkspace link_workspace;
  for (const std::size_t room_index : visit) {
    CheckCanceled(cancel);
    const bool reachable =
        active_group >= 0 && group[room_index] == active_group;
    stage("room " + std::to_string(index + 1) + "/" +
              std::to_string(visit.size()),
          0.15 + 0.75 * static_cast<double>(index) / visit.size());
    const F2CCells& cells = rooms[room_index];
    auto* region = result.add_regions();
    region->set_id(index);
    region->set_order(index + 1);
    region->set_name("Region " + std::to_string(index + 1));
    region->set_color_index(index % 8);
    const double area = RegionSegmenter::Area(cells);
    region->set_area(area);
    AppendRegionPolygons(cells, region);

    total_area += area;
    if (!reachable) {
      region->set_coverage(0.0);
      region->set_uncovered_area(area);
      region->set_swath_count(0);
      ++index;
      continue;
    }

    F2CField room_field(cells);
    room_field.SetRefPoint(F2CPoint(0.0, 0.0));
    room_field.SetCRS(frame);
    RoomCoverage room;
    ComputeAction::Result planned_room;
    const auto export_checked = [&](F2CPath& route,
                                    ComputeAction::Result& output) {
      if (route.size() < 2) {
        throw RequestException("Empty room path");
      }
      output.Clear();
      ApplyMotionLimits(route, config);
      ExportPath(route, room_field, frame, true, config.turn_point_distance,
                 output);
      const auto& path = output.nav_path();
      if (path.poses_size() == 0) {
        throw RequestException("Empty exported room path");
      }
      // Snapping an individual pose changes its neighbours' segments and
      // leaves the work states inconsistent with the navigation path.
      if (const auto blocked = connector.FirstBlockedPose(path, cancel)) {
        throw RequestException("Blocked segment at pose " +
                               std::to_string(*blocked));
      }
    };
    const auto plan_room = [&](bool with_band) {
      CheckCanceled(cancel);
      room = PlanRoom(cells, config, goal, with_band, tool_width);
      export_checked(room.path, planned_room);
    };
    try {
      plan_room(headland);
    } catch (const CanceledException&) {
      throw;
    } catch (const std::exception& error) {
      if (!headland) {
        throw;
      }
      result.add_warnings("Region " + std::to_string(index + 1) +
                          " retry without perimeter: " + error.what());
      plan_room(false);
    }
    if (!room.perimeter_warning.empty()) {
      result.add_warnings("Region " + std::to_string(index + 1) +
                          " incomplete perimeter: " + room.perimeter_warning);
    }
    // The requested spacing changes the strip density, not the tool width.
    auto report = f2c::EvaluateCoverage(cells, room.path, tool_width);
    region->set_initial_coverage(report.coverage_ratio);
    const auto append_recovery = [&] {
      CheckCanceled(cancel);
      const double inset = std::max(radius, 0.5 * config.robot_width);
      const auto centers = cells.buffer(-inset);
      const auto suffix =
          PlanRoomRecovery(room, report.uncovered, centers, connector, config,
                           goal, tool_width, cancel);
      if (suffix.swaths.size() == 0) {
        return;
      }
      // Only the residual polygons need another footprint computation.
      auto remaining =
          f2c::EvaluateCoverage(report.uncovered, suffix.path, tool_width);
      if (remaining.covered_area <= 0.0) {
        return;
      }
      // Braking can propagate across multiple states before the join.
      // Keep the primary profile intact until the extended route is accepted.
      F2CPath candidate = room.path;
      candidate += suffix.path;
      ComputeAction::Result extended;
      try {
        export_checked(candidate, extended);
      } catch (const RequestException& error) {
        result.add_warnings("Region " + std::to_string(index + 1) +
                            " recovery rejected: " + error.what());
        return;
      }
      room.path = std::move(candidate);
      planned_room.Swap(&extended);
      room.swaths.Append(suffix.swaths);
      region->set_supplemental_swaths(suffix.swaths.size());
      report.uncovered = std::move(remaining.uncovered);
      report.covered_area = report.target_area - report.uncovered.Area();
      report.coverage_ratio =
          std::clamp(report.covered_area / report.target_area, 0.0, 1.0);
    };
    if (goal.enable_supplemental_pass() && !report.uncovered.IsEmpty() &&
        report.target_area > 0.0) {
      append_recovery();
    }
    region->set_uncovered_area(report.uncovered.Area());
    ExportSwaths(room.swaths, room_field, frame, true, true, *components);
    *region->mutable_nav_path() = planned_room.nav_path();
    region->mutable_states()->CopyFrom(planned_room.coverage_path().states());
    arc_turns += room.arc_turns;
    pivot_turns += room.pivot_turns;
    link_turns += room.link_turns;
    region->set_coverage(report.coverage_ratio);
    region->set_swath_count(static_cast<int>(room.swaths.size()));
    {
      const auto& entry_pose =
          planned_room.nav_path().poses(0).pose().position();
      const std::pair<double, double> entry{entry_pose.x(), entry_pose.y()};
      if (have_cursor) {
        // Room-to-room travel is always an A* route over the occupancy grid:
        // the same distance function that orders the TSP tour also draws the
        // leg, so the tour never cuts through a wall.
        const auto link =
            connector.Connect(cursor, entry, link_workspace, cancel);
        if (!link.points.empty()) {
          F2CPath transfer;
          for (std::size_t point = 1; point < link.points.size(); ++point) {
            if (!connector.SegmentFree(link.points[point - 1],
                                       link.points[point])) {
              throw RequestException("Blocked inter-room path segment");
            }
            const auto& from = link.points[point - 1];
            const auto& to = link.points[point];
            transfer.AppendStraight({from.first, from.second},
                                    {to.first, to.second}, config.cruise_speed,
                                    f2c::types::PathSectionType::TRANSIT);
          }
          if (transfer.size() > 0) {
            ApplyMotionLimits(transfer, config);
            ComputeAction::Result exported;
            ExportPath(transfer, room_field, frame, true, 0.15, exported);
            append_path(exported, true);
            task_time += transfer.GetTaskTime();
          }
          travel += link.distance;
          ++connected;
          result.add_warnings("A* link " + std::to_string(index + 1) + ": " +
                              std::to_string(link.distance) + " m, " +
                              std::to_string(link.points.size()) + " nodes");
        } else {
          throw RequestException("No traversable connection to region " +
                                 std::to_string(index + 1));
        }
      }
      append_path(planned_room, false);
      const auto& last = nav->poses(nav->poses_size() - 1).pose().position();
      cursor = {last.x(), last.y()};
      have_cursor = true;
      ++planned;
    }
    weighted_coverage += report.coverage_ratio * area;
    task_time += room.path.GetTaskTime();
    ++index;
  }
  if (planned == 0) {
    throw RequestException("No reachable room has an executable path");
  }
  result.set_core_coverage(total_area > 0.0 ? weighted_coverage / total_area
                                            : 0.0);
  result.set_field_wkt((field + master.GetRefPoint()).ExportToWkt());
  result.set_core_wkt(result.field_wkt());
  result.set_travel_distance(travel);
  result.set_task_time(std::isfinite(task_time) ? task_time : 0.0);
  result.add_warnings("sweep turns: " + std::to_string(arc_turns) + " arc, " +
                      std::to_string(pivot_turns) + " pivot, " +
                      std::to_string(link_turns) + " link");
  result.add_warnings(std::to_string(planned) + " room(s) planned through " +
                      std::to_string(connected) + " traversable connection(s)");
  return result;
}

}  // namespace autonomy::task::coverage
