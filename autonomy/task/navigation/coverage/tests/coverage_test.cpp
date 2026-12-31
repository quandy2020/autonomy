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
 * @file coverage_test.cpp
 * @brief Native complete-coverage coverage test implementation.
 */

#include "autonomy/task/navigation/coverage/coverage_server.hpp"
#include "autonomy/task/navigation/coverage/coverage_checkpoint.hpp"
#include "autonomy/planning/planner/fields2cover/cleaning_planner.hpp"
#include "autonomy/task/navigation/coverage/work_trace.hpp"
#include <chrono>
#include <limits>
#include "autonomy/task/navigation/coverage/map_connector.hpp"
#include "autonomy/task/navigation/coverage/region_orderer.hpp"
#include "autonomy/task/navigation/coverage/region_segmenter.hpp"
#include "autonomy/task/navigation/coverage/native_execution.hpp"
#include "autonomy/task/navigation/coverage/path_segments.hpp"
#include "autonomy/task/navigation/coverage/bt/coverage_nodes.hpp"
#include "autonomy/task/navigation/coverage/tests/fake_execution.hpp"
#include <filesystem>
#include <fstream>
#include <iostream>
#include <numeric>
#include <functional>
#include <cmath>
#include <cstdlib>

using namespace autonomy::task::coverage;
void Require(bool value,const std::string& message){if(!value)throw std::runtime_error(message);}
proto::CoverageRequest Rectangle(bool hole=false) {
  proto::CoverageRequest r;r.set_frame_id("map");
  auto add=[&](std::initializer_list<std::pair<double,double>> points){auto* ring=r.add_polygons();for(auto [x,y]:points){auto* p=ring->add_coordinates();p->set_axis1(x);p->set_axis2(y);}};
  add({{0,0},{40,0},{40,30},{0,30},{0,0}});
  if(hole)add({{16,12},{16,17},{22,17},{22,12},{16,12}});
  return r;
}
proto::CoverageRequest TwoRoomMap() {
  proto::CoverageRequest r;
  r.set_frame_id("map");
  r.set_coordinates_in_cartesian_frame(true);
  r.set_generate_regions(true);
  r.set_robot_radius(0.25);
  r.mutable_headland_mode()->set_mode("CONSTANT");
  r.mutable_headland_mode()->set_width(0.6);
  auto* ring = r.add_polygons();
  for (auto [x, y] : {std::pair{0.3, 0.3}, std::pair{7.7, 0.3},
                      std::pair{7.7, 3.7}, std::pair{0.3, 3.7},
                      std::pair{0.3, 0.3}}) {
    auto* p = ring->add_coordinates();
    p->set_axis1(x);
    p->set_axis2(y);
  }
  auto* map = r.mutable_map();
  map->set_frame_id("map");
  map->set_resolution(0.1);
  map->set_width(80);
  map->set_height(40);
  map->set_origin_x(0.0);
  map->set_origin_y(0.0);
  map->set_occupied_threshold(65);
  for (int row = 0; row < 40; ++row) {
    for (int column = 0; column < 80; ++column) {
      const bool border =
          row == 0 || row == 39 || column == 0 || column == 79;
      // Wall at x = 4 with a 1.0 m door near the bottom of the map.
      const bool wall =
          column >= 39 && column <= 41 && !(row >= 2 && row < 12);
      map->add_data(border || wall ? 100 : 0);
    }
  }
  return r;
}
void RequireInsideRooms(const ComputeAction::Result& out) {
  for (const auto& pose : out.nav_path().poses()) {
    const double x = pose.pose().position().x();
    const double y = pose.pose().position().y();
    Require(x > 0.0 && x < 8.0 && y > 0.0 && y < 4.0,
            "Global path leaves the map");
    Require(!(x > 3.85 && x < 4.25 && !(y > 0.2 && y < 1.2)),
            "Global path crosses the dividing wall");
  }
}

bool CrossesDoor(const ComputeAction::Result& out) {
  for (const auto& pose : out.nav_path().poses()) {
    const double x = pose.pose().position().x();
    const double y = pose.pose().position().y();
    if (x >= 3.85 && x <= 4.25 && y > 0.2 && y < 1.2) {
      return true;
    }
  }
  return false;
}

void Success(const ComputeAction::Result& result){Require(result.error_code()==proto::NONE,"Planning failed: "+result.error_msg());Require(result.coverage_path().swaths_size()>0,"Missing swaths");}
int main(int argc,char** argv) {
  std::vector<std::pair<std::string,std::function<void()>>> tests;
  auto add=[&](std::string name,std::function<void()> test){tests.emplace_back(std::move(name),std::move(test));};
  CoverageServer server;
  add("nearest_free_keeps_row_major_ties_on_a_clipped_ring", [] {
    proto::OccupancyMap map;
    map.set_width(7);
    map.set_height(5);
    map.set_resolution(1.0);
    for (int i = 0; i < 35; ++i) map.add_data(i == 3 || i == 17 ? 0 : 100);
    MapConnector connector(map);
    Require(connector.NearestFree({0.5, 2.5}) == std::make_pair(3.5, 0.5),
            "The first free cell on the same search ring must still win");
  });
  add("tiled_route_matches_flood_through_a_single_opening", [] {
    proto::OccupancyMap map;
    map.set_width(70);
    map.set_height(66);
    map.set_resolution(1.0);
    for (int row = 0; row < 66; ++row) {
      for (int column = 0; column < 70; ++column) {
        map.add_data(column == 32 && row != 50 ? 100 : 0);
      }
    }
    MapConnector connector(map);
    const auto start = std::make_pair(0.5, 1.5);
    const auto goal = std::make_pair(68.5, 1.5);
    const auto route = connector.Connect(start, goal);
    Require(!route.points.empty() && route.points.front() == start &&
                route.points.back() == goal &&
                std::abs(route.distance - connector.Distances(start, {goal}).front()) < 1e-8,
            "The executable detour must match the room ordering cost");
    for (size_t i = 1; i < route.points.size(); ++i) {
      Require(connector.SegmentFree(route.points[i - 1], route.points[i]),
              "Dropping collinear cells must preserve wall clearance");
    }
    Require(connector.Connect({0.5, 50.5}, {69.5, 50.5}).points.size() == 2,
            "Tile boundaries must not add waypoints to a straight passage");
    int checks = 0;
    bool canceled = false;
    try {
      connector.Connect(start, goal, [&checks] { return ++checks == 2; });
    } catch (const CanceledException&) {
      canceled = true;
    }
    Require(canceled, "A long detour must allow cancellation during search");
  });
  add("room_flood_cancellation_and_workspace_reuse", [] {
    proto::OccupancyMap map;
    map.set_width(48);
    map.set_height(48);
    map.set_resolution(1.0);
    for (int i = 0; i < 48 * 48; ++i) map.add_data(0);
    MapConnector connector(map);
    std::vector<double> workspace;
    int checks = 0;
    bool canceled = false;
    try {
      connector.Distances({0.5, 0.5}, {{47.5, 47.5}}, &workspace,
                          [&checks] { return ++checks == 2; });
    } catch (const CanceledException&) {
      canceled = true;
    }
    Require(canceled, "A large flood must observe cancellation during expansion");
    const auto row = connector.Distances({47.5, 47.5}, {{0.5, 0.5}}, &workspace);
    Require(std::abs(row.front() - 47.0 * std::sqrt(2.0)) < 1e-8,
            "Canceled distances must not leak into the next matrix row");
    Require(connector.Distances({0.5, 0.5}, {}, &workspace).empty(),
            "No targets should require no raster search");
  });
  add("blocked_diagonal_is_not_a_door", [] {
    proto::OccupancyMap map;
    map.set_width(2);
    map.set_height(2);
    map.set_resolution(1.0);
    map.set_occupied_threshold(65);
    for (int value : {0, 100, 100, 0}) {
      map.add_data(value);
    }
    MapConnector connector(map);
    Require(connector.Free(0.5, 0.5) && connector.Free(1.5, 1.5),
            "Both sides of the blocked corner must be free");
    Require(!connector.SegmentFree({0.5, 0.5}, {1.5, 1.5}),
            "The final validator must reject a corner cut");
    Require(connector.Distances({0.5, 0.5}, {{1.5, 1.5}}).front() > 1e10,
            "Tour ordering must agree with route feasibility");
    Require(connector.Connect({0.5, 0.5}, {1.5, 1.5}).points.empty(),
            "A robot cannot squeeze between two touching obstacles");
  });
  add("segment_crossing_one_blocked_cell", [] {
    proto::OccupancyMap map;
    map.set_width(5);
    map.set_height(2);
    map.set_resolution(1.0);
    for (int value : {0, 100, 0, 0, 0, 0, 0, 0, 0, 0}) {
      map.add_data(value);
    }
    MapConnector connector(map);
    Require(!connector.SegmentFree({0.5, 0.5}, {4.5, 0.5}),
            "Free endpoints and midpoint cannot certify the whole segment");
    Require(connector.SegmentFree({4.5, 1.5}, {0.5, 1.5}),
            "The adjacent open lane must remain usable in reverse");
    const auto costs = connector.Distances({0.5, 1.5}, {{4.1, 1.5}, {4.8, 1.5}});
    Require(costs[0] == 4.0 && costs[1] == 4.0,
            "Two room anchors sharing one raster cell need equal finite costs");
  });
  add("recovery_approaches_each_strip_once_without_cleaning_the_gap", [] {
    Configuration config;
    config.max_transport_poses = 3;
    F2CSwaths strips;
    strips.emplace_back(F2CLineString({8, 0}, {9, 0}), 0.5);
    strips.emplace_back(F2CLineString({2, 0}, {1, 0}), 0.5);
    const auto chunks = BuildRecoverySegments(strips, {0, 0}, "map", config);
    Require(chunks.size() == 4, "Two one-metre strips require four short chunks");
    double length = 0.0;
    for (size_t i = 0; i < chunks.size(); ++i) {
      const auto& chunk = chunks[i];
      Require(chunk.work && !chunk.backward && chunk.path.header().frame_id() == "map",
              "Reorient the strip without commanding reverse travel");
      Require(chunk.requires_approach == (i == 0 || i == 2),
              "Only a new strip needs an independent tool-off approach");
      length += chunk.length;
    }
    Require(std::abs(chunks[0].path.poses(0).pose().position().x() - 1.0) < 1e-8 &&
                std::abs(chunks[2].path.poses(0).pose().position().x() - 8.0) < 1e-8 &&
                std::abs(length - 2.0) < 1e-8,
            "Nearest endpoint must come first and transfers must earn no work");
  });
  add("recovery_prioritizes_new_area_and_drops_duplicate_strips", [] {
    F2CCells residual;
    residual.ImportFromWkt(
        "MULTIPOLYGON (((0 0,1 0,1 0.1,0 0.1,0 0)),"
        "((2 0,6 0,6 1,2 1,2 0)))");
    F2CSwaths strips;
    strips.emplace_back(F2CLineString({0, 0.05}, {1, 0.05}), 1.0);
    strips.emplace_back(F2CLineString({2, 0.5}, {6, 0.5}), 1.0);
    strips.emplace_back(F2CLineString({6, 0.5}, {2, 0.5}), 1.0);
    const auto chunks = BuildRecoverySegments(strips, {0, 0.05}, "map",
                                               Configuration{}, &residual);
    Require(chunks.size() == 2 && std::abs(chunks[0].length - 4.0) < 1e-6 &&
                std::abs(chunks[1].length - 1.0) < 1e-6,
            "A nearby sliver cannot displace a high-yield strip or cause a repeat");
    Require(std::abs(residual.Area() - 4.1) < 1e-6,
            "Predicted work cannot modify the measured residual");
  });
  add("recovery_limits_fragmented_residuals", [] {
    F2CSwaths strips;
    for (int i = 0; i < 65; ++i) {
      const double x = 2.0 * i;
      strips.emplace_back(F2CLineString({x, 0}, {x + 1.0, 0}), 0.5);
    }
    const auto chunks = BuildRecoverySegments(strips, {0, 0}, "map", Configuration{});
    Require(chunks.size() == 64,
            "A fragmented residual must not create an unbounded recovery pass");
  });
  add("live_area_excludes_holes_transfers_and_repeated_work", [] {
    F2CCells target;
    target.ImportFromWkt(
        "MULTIPOLYGON (((0 0,4 0,4 2,0 2,0 0),(1 0.5,1 1.5,2 1.5,2 0.5,1 0.5)))");
    f2c::CoverageGrid grid(target, 1.0);
    using Section = f2c::types::PathSectionType;
    F2CPath trace;
    trace.AppendStraight({0, 1}, {4, 1}, 0.3, Section::TRANSIT);
    trace.AppendStraight({0, 1}, {4, 1}, 0.3, Section::EDGE);
    trace.AppendStraight({4, 1}, {0, 1}, 0.3, Section::HL_SWATH);
    grid.Observe(trace[0]);
    Require(grid.CoveredArea() == 0.0, "Tool-off transfer cannot earn area");
    grid.Observe(trace[1]);
    Require(std::abs(grid.CoveredArea() - 3.0) < 1e-8,
            "The hole must be excluded from the four-square-metre sweep");
    grid.Observe(trace[2]);
    Require(std::abs(grid.CoveredArea() - 3.0) < 1e-8,
            "Returning over the same ground cannot increase coverage");
  });
  add("tool_state_matches_edge_and_headland_coverage", [] {
    using Section = f2c::types::PathSectionType;
    for (const auto type : {Section::SWATH, Section::EDGE, Section::HL_SWATH,
                            Section::TURN, Section::TRANSIT, Section::DOCK}) {
      ComputeAction::Result plan;
      auto* state = plan.mutable_coverage_path()->add_states();
      state->set_len(1.0);
      state->set_direction(1);
      state->set_velocity(0.3);
      state->set_type(static_cast<int>(type));
      const auto segments = BuildSegments(plan, 40, false);
      const bool expected = type == Section::SWATH || type == Section::EDGE ||
                            type == Section::HL_SWATH;
      Require(segments.front().work == expected,
              "Tool activation must agree with the physical section role");
    }
  });
  add("straight_trace_retains_area_and_interval_boundaries", [] {
    F2CCells target;
    target.ImportFromWkt("MULTIPOLYGON (((0 0,4 0,4 2,0 2,0 0)))");
    WorkTrace trace;
    trace.InitializeGrid(target, 1.0);
    trace.BeginInterval(1000000000);
    for (int i = 0; i <= 100; ++i) {
      trace.Observe({0.01 * i, 1}, 1000000000LL + i * 10000000LL, 1.0);
    }
    Require(trace.Path().size() == 1 && trace.Grid() &&
                std::abs(trace.Grid()->CoveredArea() - 1.0) < 1e-8,
            "Every raw pair must update area even when the tail is extended");
    trace.BeginInterval(2100000000LL);
    trace.Observe({1, 1}, 2100000000LL, 1.0);
    trace.Observe({1.1, 1}, 2200000000LL, 1.0);
    trace.Observe({1, 1}, 2300000000LL, 1.0);
    Require(trace.Path().size() == 3 && std::abs(trace.Path()[0].len - 1.0) < 1e-8 &&
                std::abs(trace.Distance() - 1.2) < 1e-8,
            "Restart and reversal must preserve the saved prefix and return trip");
  });
  add("work_trace_rejects_cached_pre_activation_pose", [] {
    WorkTrace trace;
    trace.BeginInterval(1100000000);
    trace.Observe({0, 0}, 1000000000, 1.0);
    trace.Observe({0.1, 0}, 1100000000, 1.0);
    trace.Observe({0.2, 0}, 1200000000, 1.0);
    Require(trace.Path().size() == 1 && std::abs(trace.Distance() - 0.1) < 1e-8,
            "A recent transform can still precede tool activation");
  });
  add("rotated_map_preserves_operator_exclusions", [] {
    proto::CoverageRequest request;
    request.add_polygons();
    auto* obstacle = request.add_polygons();
    for (const auto& point : {std::pair{-1, 0}, std::pair{0, 0},
                              std::pair{0, 1}, std::pair{-1, 1}}) {
      auto* vertex = obstacle->add_coordinates();
      vertex->set_axis1(point.first);
      vertex->set_axis2(point.second);
    }
    auto* map = request.mutable_map();
    map->set_width(2);
    map->set_height(1);
    map->set_resolution(1.0);
    map->set_origin_yaw(M_PI / 2.0);
    map->add_data(0);
    map->add_data(0);
    MapConnector connector(ApplyObstaclePolygons(*map, request));
    Require(!connector.Free(-0.5, 0.5) && connector.Free(-0.5, 1.5),
            "A detour must respect the obstacle in the rotated map frame");
  });
  add("transfer_requires_a_complete_matching_planner_reply", [] {
    NavPath path;
    path.mutable_header()->set_frame_id("map");
    for (int i = 0; i < 6; ++i) {
      auto* pose = path.add_poses();
      *pose->mutable_header() = path.header();
      pose->mutable_pose()->mutable_position()->set_x(i);
    }
    auto target = path.poses(5);
    const auto parts = BuildTransferSegments(path, target, 3);
    Require(parts.size() == 3 && parts.back().path.poses_size() == 2,
            "A short final connector still needs both endpoints");
    double distance = 0.0;
    for (const auto& part : parts) {
      Require(!part.work && part.path.poses_size() <= 3 &&
                  part.path.poses(0).pose().position().x() == distance,
              "An approach must share each boundary while keeping the tool off");
      distance += part.length;
    }
    Require(distance == 5.0, "Splitting must preserve the complete detour");
    int checks = 0;
    Require(BuildTransferSegments(path, target, 3, [&] { return ++checks == 2; }).empty() &&
                checks == 2,
            "Cancellation after the first chunk must discard the entire response");
    target.mutable_header()->set_frame_id("odom");
    Require(BuildTransferSegments(path, target, 3).empty(),
            "A goal in another frame cannot authorize the returned path");
    target = path.poses(5);
    target.mutable_pose()->mutable_position()->set_x(5.2);
    Require(BuildTransferSegments(path, target, 3).empty(),
            "A reply for a different endpoint must not move the work cursor");
    path.mutable_poses(2)->mutable_pose()->mutable_position()->set_x(
        std::numeric_limits<double>::quiet_NaN());
    Require(BuildTransferSegments(path, path.poses(5), 3).empty(),
            "A finite endpoint cannot hide a nonfinite intermediate leg");
  });
  add("bypass_requires_stable_observations_and_retries_after_cooldown", [] {
    using Decision = WorkObstruction::Decision;
    using std::chrono::seconds;
    WorkObstruction obstacle;
    const auto start = WorkObstruction::Clock::time_point{};
    Require(obstacle.Observe(3, 2, 5, start) == Decision::kConfirm &&
                obstacle.Observe(3, 3, 6, start + seconds(1)) == Decision::kConfirm,
            "A moving interval cannot confirm the previous obstruction");
    Require(obstacle.Observe(3, 3, 6, start + seconds(2)) == Decision::kTryBypass,
            "A repeated observation should permit a checked bypass");
    obstacle.Failed(start + seconds(2));
    Require(obstacle.Observe(3, 3, 6, start + seconds(9)) == Decision::kCoolingDown &&
                obstacle.Observe(3, 3, 6, start + seconds(10)) == Decision::kTryBypass,
            "Failure must suppress immediate retries without blacklisting the strip");
    obstacle.Clear();
    Require(obstacle.Observe(3, 3, 6, start + seconds(11)) == Decision::kConfirm &&
                obstacle.Observe(4, 3, 6, start + seconds(12)) == Decision::kConfirm,
            "Clearance and a changed segment must invalidate old evidence");
  });
  add("blocked_work_prefix_preserves_clearance_and_original_cursor", [] {
    ComputeAction::Result plan;
    auto* state = plan.mutable_coverage_path()->add_states();
    state->set_len(4.0);
    state->set_direction(1);
    state->set_velocity(0.35);
    state->set_type(static_cast<int>(f2c::types::PathSectionType::SWATH));
    auto segment = BuildSegments(plan, 40, false).front();
    const auto original = segment.path.SerializeAsString();
    // At 25 cm spacing pose 12 is at 3 m. Reserve 75 cm before it.
    const auto prefix = ClearWorkPrefix(segment, 12, 0.75);
    Require(prefix && prefix->work && prefix->path.poses_size() == 10 &&
                std::abs(prefix->length - 2.25) < 1e-8 &&
                std::abs(prefix->path.poses(9).pose().position().x() - 2.25) < 1e-8,
            "The last commanded point must leave the requested setback");
    Require(segment.path.SerializeAsString() == original && segment.length == 4.0,
            "Validation alone cannot remove work from the original chunk");
    for (int index : {-1, 0, 1, 4, segment.path.poses_size()}) {
      Require(!ClearWorkPrefix(segment, index, 0.75),
              "Invalid or too-close obstacles must not produce motion");
    }
    // The last blocked point is at 2 m. Do not start in a free island
    // between obstacles or include the bypass distance in working length.
    const auto suffix = ClearWorkSuffix(segment, 8, 0.75);
    Require(suffix && suffix->work && !suffix->backward &&
                suffix->path.poses_size() == 6 &&
                std::abs(suffix->path.poses(0).pose().position().x() - 2.75) < 1e-8 &&
                std::abs(suffix->path.poses(5).pose().position().x() - 4.0) < 1e-8 &&
                std::abs(suffix->length - 1.25) < 1e-8 &&
                segment.path.SerializeAsString() == original,
            "A bypass candidate must retain direction and leave the gap pending");
    for (int index : {-1, 11, 16, segment.path.poses_size()}) {
      Require(!ClearWorkSuffix(segment, index, 0.75),
              "No bypass for invalid indices or a short tail");
    }
    segment.backward = true;
    Require(!ClearWorkPrefix(segment, 12, 0.75) &&
                !ClearWorkSuffix(segment, 8, 0.75),
            "Never split reverse travel");
    segment.backward = false;
    segment.length += 0.5;
    Require(!ClearWorkPrefix(segment, 12, 0.75),
            "A bent route cannot be trimmed by a straight-line distance");
  });
  add("resume_only_contiguous_observed_work_with_overlap", [] {
    ComputeAction::Result plan;
    auto* state = plan.mutable_coverage_path()->add_states();
    state->set_len(2.0);
    state->set_direction(1);
    state->set_velocity(0.35);
    constexpr auto work = f2c::types::PathSectionType::SWATH;
    state->set_type(static_cast<int>(work));
    auto segment = BuildSegments(plan, 40, false).front();
    F2CPath trace;
    trace.AppendStraight({5, 0}, {6, 0}, 0.35, work);
    trace.AppendStraight({0, 0}, {1, 0}, 0.35, work);
    Require(TrimObservedPrefix(&segment, trace, 0, 0.05) == 0.0,
            "Previous dispatch must not justify skipping work");
    const double cut = TrimObservedPrefix(&segment, trace, 1, 0.05);
    const auto& path = segment.path;
    Require(std::abs(cut - 0.95) < 1e-6 &&
                std::abs(path.poses(0).pose().position().x() - 0.95) < 1e-6 &&
                std::abs(segment.length - 1.05) < 1e-6 &&
                std::abs(path.poses(path.poses_size() - 1).pose().position().x() -
                         2.0) < 1e-6,
            "Resume must retain overlap and the planned endpoint");

    const auto original = path.SerializeAsString();
    for (const auto& end : {F2CPoint(1.4, 0.2), F2CPoint(1.1, 0.0)}) {
      F2CPath unreliable;
      unreliable.AppendStraight({0.95, 0}, {1.3, 0}, 0.35, work);
      unreliable.AppendStraight({1.3, 0}, end, 0.35, work);
      Require(TrimObservedPrefix(&segment, unreliable, 0, 0.05) == 0.0 &&
                  path.SerializeAsString() == original,
              "Lateral deviation or backtracking must preserve the route");
    }
  });
  add("transport_chunks_retain_work_direction_and_transfer_role", [] {
    ComputeAction::Result plan;
    auto* states = plan.mutable_coverage_path();
    auto* work = states->add_states();
    work->set_len(2.0);
    work->set_type(static_cast<int>(f2c::types::PathSectionType::SWATH));
    work->set_direction(-1);
    work->set_velocity(0.35);
    auto* transfer = states->add_states();
    transfer->set_x(-2.0);
    transfer->set_len(2.0);
    transfer->set_type(static_cast<int>(f2c::types::PathSectionType::TRANSIT));
    transfer->set_direction(1);
    transfer->set_velocity(0.6);
    const auto segments = BuildSegments(plan, 3, true);
    double work_length = 0.0;
    double transfer_length = 0.0;
    for (const auto& segment : segments) {
      Require(segment.path.poses_size() <= 3, "Respect the pose budget");
      if (segment.work) {
        Require(!segment.transit && segment.backward && segment.velocity == 0.35,
                "Splitting work must preserve reverse drive and tool speed");
        work_length += segment.length;
      } else {
        Require(segment.transit && !segment.backward && segment.velocity == 0.6,
                "Only the original transit may be rerouted");
        transfer_length += segment.length;
      }
    }
    Require(std::abs(work_length - 2.0) < 1e-8 &&
                std::abs(transfer_length - 2.0) < 1e-8,
            "Splitting cannot reclassify or lose distance");
  });
  add("observations_do_not_bridge_tool_or_pose_gaps", [] {
    WorkTrace trace;
    trace.Observe({0, 0}, 1000000000, 1.0);
    trace.Observe({0.1, 0}, 1100000000, 1.0);
    trace.EndInterval();
    trace.Observe({3, 0}, 1200000000, 1.0);
    trace.Observe({3.1, 0}, 1300000000, 1.0);
    trace.MissingPose();
    trace.MissingPose();
    trace.Observe({4, 0}, 1500000000, 1.0);
    trace.Observe({8, 0}, 1600000000, 1.0);
    trace.Observe({8.1, 0}, 1700000000, 1.0);
    Require(trace.Breaks() == 2 && trace.Path().size() == 3 &&
                std::abs(trace.Distance() - 0.3) < 1e-8,
            "Only consecutive valid work samples contribute distance");
  });
  add("checkpoint_rejects_changed_route_and_skipped_work", [] {
    namespace fs = std::filesystem;
    const auto root = fs::temp_directory_path() /
        ("autonomy-coverage-" + std::to_string(
            std::chrono::steady_clock::now().time_since_epoch().count()));
    Require(fs::create_directory(root), "Need an isolated checkpoint root");
    Configuration config;
    config.checkpoint_directory = root.string();
    NavigateAction::Goal goal;
    goal.set_task_id("checkpoint-test");
    goal.set_save_progress(true);
    *goal.mutable_request() = TwoRoomMap();
    ComputeAction::Result plan;
    plan.mutable_nav_path()->mutable_header()->set_frame_id("map");
    plan.mutable_coverage_path()->add_states()->set_len(3.0);
    CoverageCheckpoint checkpoint;
    Require(checkpoint.Open(config, goal, plan, 3) == 0,
            "A new task cannot inherit progress");
    checkpoint.Commit(1);
    bool rejected = false;
    try {
      checkpoint.Commit(3);
    } catch (const RequestException&) {
      rejected = true;
    }
    Require(rejected, "A skipped segment cannot be confirmed");
    goal.set_save_progress(false);
    goal.set_resume_from_checkpoint(true);
    Configuration merged_config = config;
    merged_config.merge_speed_segments = true;
    rejected = false;
    try {
      CoverageCheckpoint incompatible;
      incompatible.Open(merged_config, goal, plan, 3);
    } catch (const RequestException&) {
      rejected = true;
    }
    Require(rejected, "Matching counts cannot authorize a different segmentation policy");
    CoverageCheckpoint resumed;
    Require(resumed.Open(config, goal, plan, 3) == 1,
            "A restart must retry the first unfinished transport segment");
    const auto rejects = [&] {
      try {
        CoverageCheckpoint fresh;
        fresh.Open(config, goal, plan, 3);
        return false;
      } catch (const RequestException&) {
        return true;
      }
    };
    plan.mutable_coverage_path()->mutable_states(0)->set_len(4.0);
    Require(rejects(), "A changed route cannot reuse old progress");
    CoverageCheckpoint mismatched;
    try {
      mismatched.Open(config, goal, plan, 3);
    } catch (const RequestException&) {
      // A failed open must not leave a writable cursor.
    }
    rejected = false;
    try {
      mismatched.Commit(1);
    } catch (const RequestException&) {
      rejected = true;
    }
    Require(rejected, "A rejected plan must not overwrite the original cursor");
    plan.mutable_coverage_path()->mutable_states(0)->set_len(3.0);
    goal.mutable_request()->mutable_map()->set_data(0, 0);
    Require(rejects(), "A changed map must invalidate the saved cursor");
    goal.mutable_request()->mutable_map()->set_data(0, 100);
    std::ofstream(root / goal.task_id() / "progress") << "2 2\n";
    Require(rejects(), "Reject inconsistent remaining and completed counts");
    goal.set_task_id("../escape");
    Require(rejects(), "External task IDs must stay under the configured root");
    auto delayed = goal;
    delayed.set_task_id("deferred-work");
    delayed.set_save_progress(true);
    delayed.set_resume_from_checkpoint(false);
    delayed.set_dynamic_replanning(true);
    delayed.set_defer_blocked_work(true);
    CoverageCheckpoint queue;
    queue.Open(config, delayed, plan, 5);
    queue.Commit(1, nullptr, 0, {0});
    queue.Commit(2, nullptr, 0, {0, 2});
    delayed.set_save_progress(false);
    delayed.set_resume_from_checkpoint(true);
    CoverageCheckpoint retry;
    Require(retry.Open(config, delayed, plan, 5) == 2 &&
                retry.Deferred() == std::vector<size_t>({0, 2}),
            "Two detours must leave both work segments pending across restart");
    rejected = false;
    try {
      retry.Commit(3, nullptr, 0, {2});
    } catch (const RequestException&) {
      rejected = true;
    }
    Require(rejected, "A commit must not silently remove deferred work");
    retry.Commit(3, nullptr, 0, {0, 2});
    retry.Commit(4, nullptr, 0, {0, 2});
    CoverageCheckpoint tail;
    Require(tail.Open(config, delayed, plan, 5) == 4 && tail.Deferred().back() == 2,
            "A restart during the final pass must retain the last retry");
    std::ofstream(root / delayed.task_id() / "progress") << "2 3 2 0 0\n";
    rejected = false;
    try {
      CoverageCheckpoint corrupt;
      corrupt.Open(config, delayed, plan, 5);
    } catch (const RequestException&) {
      rejected = true;
    }
    Require(rejected, "Duplicate deferred indices must not displace real work");
    goal.set_task_id("tracked-task");
    goal.set_track_work(true);
    goal.set_tool_required(true);
    goal.set_save_progress(true);
    goal.set_resume_from_checkpoint(false);
    CoverageCheckpoint tracked;
    tracked.Open(config, goal, plan, 3);
    F2CPath trace;
    trace.AppendStraight({1, 1}, {2, 1}, 1.0, f2c::types::PathSectionType::SWATH);
    tracked.Commit(1, &trace);
    trace.AppendStraight({2, 1}, {3, 1}, 1.0, f2c::types::PathSectionType::SWATH);
    tracked.Commit(2, &trace, 1);
    std::ofstream(root / goal.task_id() / "work-3.pb") << "interrupted";
    goal.set_save_progress(false);
    goal.set_resume_from_checkpoint(true);
    CoverageCheckpoint restored;
    Require(restored.Open(config, goal, plan, 3) == 2,
            "A partial write must not advance the cursor");
    const auto prior = restored.LoadPriorWork();
    Require(prior.size() == 2 && prior.AtEnd().Distance(F2CPoint(3, 1)) < 1e-8,
            "Load each committed observation once and ignore later files");
    F2CCells target;
    target.ImportFromWkt("MULTIPOLYGON (((0 0,4 0,4 2,0 2,0 0)))");
    const auto current = f2c::EvaluateCoverage(target, trace, 0.5);
    const auto historic = f2c::EvaluateCoverage(current.uncovered, prior, 0.5);
    Require(std::abs(current.covered_area - 1.0) < 1e-6 &&
                historic.covered_area < 1e-6,
            "A repeated pass cannot contribute the same area twice");
    // A periodic write followed by cancellation must replace, not append,
    // the same invocation's measurements. Neither advances the route cursor.
    constexpr auto work = f2c::types::PathSectionType::SWATH;
    F2CPath partial;
    partial.AppendStraight({3, 1}, {4, 1}, 1.0, work);
    restored.Snapshot(partial, 0, true, false);
    restored.Snapshot(partial, 0, true, true);
    CoverageCheckpoint interrupted;
    Require(interrupted.Open(config, goal, plan, 3) == 2 &&
                interrupted.LoadPriorWork().size() == 3 &&
                interrupted.RestoredPrefixes().size() == 1,
            "Pending work must survive restart exactly once without route credit");

    F2CPath continuation;
    continuation.AppendStraight({3.95, 1}, {5, 1}, 1.0, work);
    interrupted.Snapshot(continuation, 0, true, true);
    CoverageCheckpoint twice;
    Require(twice.Open(config, goal, plan, 3) == 2 &&
                twice.RestoredPrefixes().size() == 2,
            "Overlapping dispatches must be replayed separately after two stops");
    F2CPath finish;
    finish.AppendStraight({4.95, 1}, {6, 1}, 1.0, work);
    twice.Commit(3, &finish);
    CoverageCheckpoint complete;
    Require(complete.Open(config, goal, plan, 3) == 3 &&
                complete.RestoredPrefixes().empty() &&
                complete.LoadPriorWork().size() == 5,
            "A stale pending file must not duplicate an already committed prefix");

    F2CPath recovery;
    recovery.AppendStraight({1, 2}, {2, 2}, 1.0, work);
    complete.Snapshot(recovery, 0, false, true);
    CoverageCheckpoint recovered;
    Require(recovered.Open(config, goal, plan, 3) == 3 &&
                recovered.RestoredPrefixes().empty() &&
                recovered.LoadPriorWork().size() == 6,
            "Recovery observations affect the residual without moving the cursor");
    std::ofstream(root / goal.task_id() / "pending.pb") << "truncated";
    rejected = false;
    try {
      CoverageCheckpoint damaged;
      damaged.Open(config, goal, plan, 3);
    } catch (const RequestException&) {
      rejected = true;
    }
    Require(rejected, "Corrupt pending work cannot authorize prefix trimming");

    goal.set_task_id("blocked-snapshot");
    goal.set_save_progress(true);
    goal.set_resume_from_checkpoint(false);
    CoverageCheckpoint writer;
    writer.Open(config, goal, plan, 3);
    F2CPath long_trace;
    for (int i = 0; i < 513; ++i) {
      long_trace.AppendStraight({0.01 * i, 1}, {0.01 * (i + 1), 1}, 1.0, work);
    }
    writer.Snapshot(long_trace, 0, true, false);
    long_trace.GetStates().back().len = 0.08;
    writer.Snapshot(long_trace, 0, true, true);
    const auto directory = root / goal.task_id();
    Require(fs::file_size(directory / "pending.pb") <
                fs::file_size(directory / "pending-256.pb"),
            "The published tail must not repeat the frozen prefix");
    goal.set_save_progress(false);
    goal.set_resume_from_checkpoint(true);
    const auto block = directory / "pending-512.pb";
    fs::rename(block, directory / "withheld.pb");
    Require(rejects(), "A missing published block cannot authorize a shorter resume");
    fs::rename(directory / "withheld.pb", block);
    std::ofstream(directory / "pending-768.pb") << "unpublished";
    CoverageCheckpoint restarted;
    Require(restarted.Open(config, goal, plan, 3) == 0 &&
                restarted.LoadPriorWork().size() == 513 &&
                restarted.LoadPriorWork().AtEnd().Distance(F2CPoint(5.2, 1)) < 1e-8,
            "Replay only published blocks and the latest mutable tail");
    restarted.Snapshot(continuation, 0, true, true);
    CoverageCheckpoint replay;
    replay.Open(config, goal, plan, 3);
    const auto prefixes = replay.RestoredPrefixes();
    Require(prefixes.size() == 2 && prefixes[0].size() == 513 && prefixes[1].size() == 1,
            "Dispatch boundaries are absolute across blocks and restarts");
    replay.Commit(1, &finish);
    CoverageCheckpoint committed;
    Require(committed.Open(config, goal, plan, 3) == 1 &&
                committed.LoadPriorWork().size() == 515 && committed.RestoredPrefixes().empty(),
            "A committed segment supersedes all of its pending blocks");
    fs::remove_all(root);
  });
  add("balanced_requires_opposite_entry_and_exit_on_middle_strip", [] {
    F2CCells target;
    target.ImportFromWkt("MULTIPOLYGON (((0 0,10 0,10 3,0 3,0 0)))");
    F2CSwaths strips;
    strips.emplace_back(F2CLineString({0, 0.5}, {1, 0.5}), 1.0);
    strips.emplace_back(F2CLineString({0, 1.5}, {10, 1.5}), 1.0);
    strips.emplace_back(F2CLineString({0, 2.5}, {1, 2.5}), 1.0);
    // Both short strips lie on the left. One transfer must cross nine metres.
    const double transit = 1.0 + std::sqrt(82.0);
    const double expected = 2.0 * (1.0 - 12.0 / 30.0) + (12.0 + transit + 2.0) / 30.0;
    const double score = f2c::obj::Balanced().ComputeCost(target.GetGeometry(0), strips);
    Require(std::abs(score - expected) < 1e-6,
            "A strip cannot enter and exit through the same endpoint");
  });
  add("narrow_corridor_uses_center_when_all_fixed_offsets_miss", [] {
    F2CCells target;
    target.ImportFromWkt("MULTIPOLYGON (((0 0,8 0,8 0.1,0 0.1,0 0)))");
    f2c::sg::BruteForce generator;
    const auto strips = generator.GenerateSwaths(0.0, 1.0, target.GetGeometry(0));
    Require(strips.size() == 1 && std::abs(strips[0].Length() - 8.0) < 1e-6 &&
                std::abs(strips[0].StartPoint().GetY() - 0.05) < 1e-6,
            "A narrow navigable centre region still needs a full-length pass");
  });
  add("physical_overlap_excludes_outside_area_and_counts_extra_passes", [] {
    F2CCells target;
    target.ImportFromWkt("MULTIPOLYGON (((0 0,4 0,4 2,0 2,0 0)))");
    F2CSwaths strips;
    for (double y : {0.5, 1.5}) {
      strips.emplace_back(F2CLineString({0, y}, {4, y}), 1.0);
    }
    double repeated = 0.0;
    const double covered = f2c::obj::FieldCoverage::Measure(target, strips, 2.0,
                                                           &repeated);
    Require(std::abs(covered - 1.0) < 1e-6 && std::abs(repeated - 0.5) < 1e-6,
            "Only the shared four square metres inside the target count twice");
    const auto cell = target.GetGeometry(0);
    const double nominal = f2c::obj::Balanced(1.0).ComputeCost(cell, strips);
    const double wide = f2c::obj::Balanced(2.0).ComputeCost(cell, strips);
    Require(std::abs(wide - nominal - 0.5) < 1e-6,
            "Equal route lengths must not hide a physical overlap penalty");
  });
  add("adaptive_balanced_heading_accepts_physical_width_override", [&] {
    auto request = Rectangle();
    request.set_robot_radius(0.6);
    request.set_swath_spacing(1.0);
    auto* mode = request.mutable_swath_mode();
    mode->set_mode("ADAPTIVE");
    mode->set_objective("BALANCED");
    mode->set_step_angle(M_PI / 180.0);
    request.set_generate_path(false);
    const auto plan = server.Compute(request);
    Success(plan);
    Require(plan.coverage_path().swaths_size() > 0 &&
                std::abs(plan.coverage_path().swaths(0).width() - 1.0) < 1e-8,
            "Scoring with physical width must preserve the requested spacing");
  });
  add("balanced_swath_objective", [&] {
    auto request = Rectangle();
    auto* mode = request.mutable_swath_mode();
    mode->set_mode("BRUTE_FORCE");
    mode->set_objective("BALANCED");
    mode->set_step_angle(M_PI / 2.0);
    Success(server.Compute(request));
  });
  add("merged_speed_changes_keep_each_transport_cap_local", [] {
    ComputeAction::Result plan;
    double x = 0.0;
    for (double speed : {0.8, 0.6, 0.2, 0.4}) {
      auto* state = plan.mutable_coverage_path()->add_states();
      state->set_x(x);
      state->set_len(0.25);
      state->set_direction(1);
      state->set_type(static_cast<int>(f2c::types::PathSectionType::SWATH));
      state->set_velocity(speed);
      x += 0.25;
    }
    Require(BuildSegments(plan, 3, false).size() == 4,
            "Existing goals keep their speed boundaries by default");
    const auto merged = BuildSegments(plan, 3, false, true);
    Require(merged.size() == 2 && merged[0].velocity == 0.6 &&
                merged[1].velocity == 0.2 && merged[0].length == 0.5 &&
                merged[1].length == 0.5,
            "A full chunk must not inherit a cap from the following chunk");
    Require(merged[0].path.poses(2).pose().position().x() ==
                merged[1].path.poses(0).pose().position().x(),
            "Speed coalescing must retain the common boundary");
    plan.mutable_coverage_path()->mutable_states(2)->set_direction(-1);
    const auto reverse = BuildSegments(plan, 40, true, true);
    Require(reverse.size() == 3 && reverse[1].backward,
            "Direction changes must survive speed coalescing");
  });
  add("transport_preserves_explicit_stop_between_equal_speed_runs", [] {
    ComputeAction::Result plan;
    double x = 0.0;
    for (double length : {1.0, 0.0, 1.0}) {
      auto* state = plan.mutable_coverage_path()->add_states();
      state->set_x(x);
      state->set_len(length);
      state->set_direction(1);
      state->set_type(static_cast<int>(f2c::types::PathSectionType::SWATH));
      state->set_velocity(length > 0.0 ? 0.4 : 0.0);
      x += length;
    }
    const auto segments = BuildSegments(plan, 40, false, true);
    Require(segments.size() == 2 && segments[1].path.poses(0).pose().position().x() == 1.0,
            "Equal speeds cannot erase an intentional stop at the shared pose");
  });
  add("motion_profile_preserves_tool_caps_and_brakes_before_slow_work", [] {
    Configuration config;
    config.cruise_speed = 1.0;
    config.turn_speed = 1.0;
    config.max_linear_accel = 0.5;
    config.max_linear_decel = 0.25;
    F2CPath path;
    for (double speed : {1.0, 1.0, 0.2, 1.0, 1.0, 1.0}) {
      path.AddState(path.size() ? path.AtEnd() : F2CPoint(0, 0), 0.0, 0.2,
                    f2c::types::PathDirection::FORWARD,
                    f2c::types::PathSectionType::SWATH, speed);
    }
    ApplyMotionLimits(path, config);
    Require(std::abs(path[2].velocity - 0.2) < 1e-8 &&
                std::abs(path[1].velocity - std::sqrt(0.14)) < 1e-8 &&
                std::abs(path[0].velocity - std::sqrt(0.24)) < 1e-8,
            "A slower implement must propagate braking into earlier work");
    Require(path[3].velocity <= std::sqrt(0.24) + 1e-8 &&
                path.back().velocity <= std::sqrt(0.1) + 1e-8,
            "Reacceleration and stopping distance must remain bounded");
  });
  add("incomplete_longitudinal_limits_are_rejected", [] {
    Configuration config;
    config.max_linear_accel = 0.5;
    bool rejected = false;
    try {
      CoverageServer invalid(config);
    } catch (const std::exception&) {
      rejected = true;
    }
    Require(rejected, "Acceleration without a braking constraint is incomplete");
  });
  add("negative_curvature_limit_rejected", [] {
    Configuration config;
    config.max_lateral_accel = -0.1;
    bool rejected = false;
    try {
      CoverageServer invalid(config);
    } catch (const std::invalid_argument&) {
      rejected = true;
    }
    Require(rejected, "Negative lateral acceleration cannot disable the limit");
  });
  add("recovery_requires_map_regions_and_valid_area", [&] {
    auto field = Rectangle();
    field.set_enable_supplemental_pass(true);
    Require(server.Compute(field).error_code() == proto::INVALID_REQUEST,
            "Polygon-only requests must not silently ignore map recovery");
    auto map = TwoRoomMap();
    map.set_enable_supplemental_pass(true);
    map.set_min_gap_area(-0.01);
    Require(server.Compute(map).error_code() == proto::INVALID_REQUEST,
            "Negative patch area must be rejected before planning");
  });
  add("recovery_keeps_primary_route_when_all_gaps_are_filtered", [] {
    Configuration config;
    config.robot_width = 0.3;
    config.operation_width = 0.5;
    config.min_turning_radius = 0.3;
    config.headland_width = 0.6;
    CoverageServer planner(config);
    auto request = TwoRoomMap();
    const auto original = planner.Compute(request);
    Require(original.error_code() == proto::NONE && original.regions_size() == 2,
            "Primary route must reach both rooms");
    const auto& components = original.coverage_path();
    Require(components.velocities_size() == original.nav_path().poses_size() &&
                components.is_backward_size() == original.nav_path().poses_size(),
            "Every global pose needs aligned speed and direction metadata");
    double transfer_length = 0.0;
    for (const auto& state : components.states()) {
      if (state.type() == static_cast<int>(f2c::types::PathSectionType::TRANSIT)) {
        transfer_length += state.len();
      }
    }
    Require(transfer_length > 0.0 &&
                std::abs(transfer_length - original.travel_distance()) < 1e-5,
            "Execution states must carry the complete inter-room grid route");
    request.set_enable_supplemental_pass(true);
    request.set_min_gap_area(100.0);
    const auto filtered = planner.Compute(request);
    Require(filtered.error_code() == proto::NONE &&
                filtered.regions_size() == original.regions_size(),
            "Filtering every candidate must preserve both rooms");
    for (int i = 0; i < filtered.regions_size(); ++i) {
      const auto& before = original.regions(i);
      const auto& after = filtered.regions(i);
      Require(before.supplemental_swaths() == 0 && after.supplemental_swaths() == 0,
              "Neither disabled nor filtered recovery may append work");
      Require(after.nav_path().poses_size() == before.nav_path().poses_size() &&
                  std::abs(after.coverage() - before.coverage()) < 1e-8 &&
                  std::abs(after.initial_coverage() - after.coverage()) < 1e-8,
              "Recovery must retain primary path and footprint");
      Require(std::abs(after.uncovered_area() -
                       after.area() * (1.0 - after.coverage())) < 1e-5,
              "The report must account for all residual area");
    }
  });
  add("complete_rect",[&]{auto result=server.Compute(Rectangle());Success(result);Require(result.core_coverage()>.95,"Coverage below 95%");Require(result.nav_path().poses_size()>0,"Missing nav path");});
  add("complete_hole",[&]{auto result=server.Compute(Rectangle(true));Success(result);Require(result.core_coverage()>.95,"Hole core coverage below 95%");});
  add("robot_radius_drives_swath",[&]{auto r=Rectangle();r.set_robot_radius(0.3);auto out=server.Compute(r);Success(out);Require(out.coverage_path().swaths_size()>1,"Radius did not raise swath count");for(const auto& s:out.coverage_path().swaths())Require(std::abs(s.width()-0.6)<1e-9,"Swath width is not twice the radius");});
  add("invalid_robot_radius",[&]{auto r=Rectangle();r.set_robot_radius(0);Require(server.Compute(r).error_code()==proto::INVALID_REQUEST,"Zero radius accepted");r.set_robot_radius(-1);Require(server.Compute(r).error_code()==proto::INVALID_REQUEST,"Negative radius accepted");r.set_robot_radius(NAN);Require(server.Compute(r).error_code()==proto::INVALID_REQUEST,"NaN radius accepted");});
  add("region_order_avoids_directed_dead_end_and_rejects_partial_tours", [] {
    const double blocked = std::numeric_limits<double>::infinity();
    const std::vector<std::vector<double>> costs{
        {0, 1, 3}, {blocked, 0, blocked}, {blocked, 2, 0}};
    const auto route = RegionOrderer::Order(costs, {0, blocked, blocked});
    Require(route.order == std::vector<std::size_t>({0, 2, 1}) &&
                route.distance == 5.0,
            "A cheap first leg must not strand a reachable room");
    Require(RegionOrderer::Order(costs, {blocked, blocked, blocked}).order.empty(),
            "An unreachable start cannot be used as a room index");
    Require(RegionOrderer::Order(costs, {blocked, 0, blocked}).order.empty(),
            "An incomplete directed tour must not silently drop rooms");
  });
  add("large_directed_tour_preserves_one_way_edges", [] {
    constexpr std::size_t count = 15;
    const double blocked = std::numeric_limits<double>::max() / 4.0;
    std::vector<std::vector<double>> costs(count, std::vector<double>(count, blocked));
    std::vector<double> start(count, blocked);
    start[0] = 0.0;
    for (std::size_t i = 1; i < count; ++i) costs[i - 1][i] = 1.0;
    const auto route = RegionOrderer::Order(costs, start);
    Require(route.order.size() == count && route.distance == 14.0,
            "Reversal must account for unreachable internal edges");
    costs[7][8] = blocked;
    Require(RegionOrderer::Order(costs, start).order.empty(),
            "An unreachable matrix sentinel must not become a costly shortcut");
  });
  add("region_tsp",[]{std::vector<std::pair<double,double>> points{{0,0},{10,0},{10,10},{0,10}};const auto result=RegionOrderer::Order(points,0,0);Require(result.order.size()==4,"TSP dropped rooms");Require(std::abs(result.distance-30.0)<1e-6,"TSP distance should be 30 m");});
  add("region_split",[&]{auto r=Rectangle();r.set_generate_regions(true);r.set_region_columns(2);r.set_region_rows(2);auto out=server.Compute(r);Require(out.error_code()==proto::NONE,std::string("Region split failed: ")+out.error_msg());Require(out.regions_size()==4,"Expected four regions");double area=0;for(const auto& region:out.regions()){area+=region.area();Require(region.states_size()>0,"Region has no coverage states");Require(region.polygons_size()>0,"Region has no polygon");}Require(std::abs(area-1200.0)<1.0,"Region areas do not sum to the field");});
  add("region_tsp_matrix",[]{std::vector<std::vector<double>> c{{0,1,9},{1,0,1},{9,1,0}};std::vector<double> s{0,5,5};const auto r=RegionOrderer::Order(c,s);Require(r.order.size()==3,"Matrix TSP dropped rooms");Require(r.order[0]==0&&r.order[1]==1&&r.order[2]==2,"Matrix TSP order wrong");Require(std::abs(r.distance-2.0)<1e-9,"Matrix TSP cost wrong");});
  add("swath_spacing_override",[&]{auto r=Rectangle();r.set_robot_radius(0.4);r.set_swath_spacing(1.0);auto out=server.Compute(r);Success(out);for(const auto& s:out.coverage_path().swaths())Require(std::abs(s.width()-1.0)<1e-9,"Swath width ignores swath_spacing");auto wide=Rectangle();wide.set_robot_radius(0.4);wide.set_swath_spacing(2.0);auto wide_out=server.Compute(wide);Success(wide_out);Require(out.coverage_path().swaths_size()>wide_out.coverage_path().swaths_size(),"Tighter spacing should produce more swaths");});
  add("invalid_swath_spacing",[&]{auto r=Rectangle();r.set_swath_spacing(0);Require(server.Compute(r).error_code()==proto::INVALID_REQUEST,"Zero spacing accepted");r.set_swath_spacing(-1);Require(server.Compute(r).error_code()==proto::INVALID_REQUEST,"Negative spacing accepted");});
  add("map_rooms_connect_through_door",[&]{Configuration tight;tight.robot_width=0.3;tight.operation_width=0.5;tight.min_turning_radius=0.3;tight.headland_width=0.6;CoverageServer map_server(tight);auto r=TwoRoomMap();auto out=map_server.Compute(r);Require(out.error_code()==proto::NONE,std::string("Map plan failed: ")+out.error_msg());Require(out.regions_size()==2,"Expected two rooms");Require(out.nav_path().poses_size()>0,"Missing global path");RequireInsideRooms(out);Require(CrossesDoor(out),"Global path never passes through the door");});
  add("flags_path_requires_route",[&]{auto r=Rectangle();r.set_generate_route(false);Require(server.Compute(r).error_code()==proto::INVALID_REQUEST,"Bad flag combination accepted");});
  add("swaths_only",[&]{auto r=Rectangle();r.set_generate_route(false);r.set_generate_path(false);auto out=server.Compute(r);Success(out);Require(!out.coverage_path().swaths_ordered()&&out.nav_path().poses().empty(),"Wrong stage output");});
  add("route_only",[&]{auto r=Rectangle();r.set_generate_path(false);auto out=server.Compute(r);Success(out);Require(out.coverage_path().swaths_ordered()&&!out.coverage_path().contains_turns(),"Wrong route output");});
  add("no_headland",[&]{auto r=Rectangle();r.set_generate_headland(false);r.set_generate_path(false);Success(server.Compute(r));});
  add("empty_input",[&]{Require(server.Compute({}).error_code()==proto::INVALID_REQUEST,"Empty field accepted");});
  add("nonfinite_input",[&]{auto r=Rectangle();r.mutable_polygons(0)->mutable_coordinates(0)->set_axis1(NAN);Require(server.Compute(r).error_code()==proto::INVALID_REQUEST,"NaN accepted");});
  add("self_intersection",[&]{auto r=Rectangle();auto* ring=r.mutable_polygons(0);ring->mutable_coordinates(1)->set_axis1(40);ring->mutable_coordinates(1)->set_axis2(30);ring->mutable_coordinates(2)->set_axis1(40);ring->mutable_coordinates(2)->set_axis2(0);Require(server.Compute(r).error_code()==proto::INVALID_REQUEST,"Self-intersecting polygon accepted");});
  add("collapsed_headland",[&]{auto r=Rectangle();r.mutable_headland_mode()->set_mode("CONSTANT");r.mutable_headland_mode()->set_width(100);auto out=server.Compute(r);Require(out.error_code()!=proto::NONE&&out.nav_path().poses().empty(),"Collapsed field accepted");});
  add("cancel_before_start",[&]{Require(server.Compute(Rectangle(),[]{return true;}).error_code()==proto::CANCELED,"Cancel ignored");});
  add("cancel_between_stages",[&]{bool canceled=false;auto out=server.Compute(Rectangle(),[&]{return canceled;},[&](const auto& stage,double){if(stage=="swaths")canceled=true;});Require(out.error_code()==proto::CANCELED&&out.nav_path().poses().empty(),"Partial plan leaked after cancellation");});
  for(const std::string mode:{"BOUSTROPHEDON","SNAKE","SPIRAL","TSP"})add("route_"+mode,[&,mode]{auto r=Rectangle();r.mutable_route_mode()->set_mode(mode);r.mutable_route_mode()->set_spiral_n(4);r.mutable_route_mode()->set_tsp_d_tol(1e-4);r.mutable_route_mode()->set_tsp_time_limit(1);r.mutable_route_mode()->set_tsp_redirect_swaths(true);Success(server.Compute(r));});
  add("custom_route",[&]{auto r=Rectangle();r.set_generate_path(false);const auto baseline=server.Compute(r);Success(baseline);r.mutable_route_mode()->set_mode("CUSTOM");for(unsigned i=0;i<static_cast<unsigned>(baseline.coverage_path().swaths_size());++i)r.mutable_route_mode()->add_custom_order(i);Success(server.Compute(r));});
  add("bad_custom_permutation",[&]{auto r=Rectangle();r.mutable_route_mode()->set_mode("CUSTOM");r.mutable_route_mode()->add_custom_order(0);Require(server.Compute(r).error_code()==proto::INVALID_MODE_SET,"Invalid custom order accepted");});
  for(const std::string objective:{"LENGTH","NUMBER","NUMBER_MODIFIED","COVERAGE"})add("objective_"+objective,[&,objective]{auto r=Rectangle();r.set_generate_path(false);r.mutable_swath_mode()->set_mode("SET_ANGLE");r.mutable_swath_mode()->set_objective(objective);Success(server.Compute(r));});
  add("incomplete_swath_mode",[&]{auto r=Rectangle();r.mutable_swath_mode()->set_mode("SET_ANGLE");Require(server.Compute(r).error_code()==proto::INVALID_MODE_SET,"Partial override accepted");});
  add("invalid_step_angle",[&]{auto r=Rectangle();r.mutable_swath_mode()->set_mode("BRUTE_FORCE");r.mutable_swath_mode()->set_objective("NUMBER");r.mutable_swath_mode()->set_step_angle(0);Require(server.Compute(r).error_code()==proto::INVALID_REQUEST,"Zero step accepted");});
  add("invalid_path_mode",[&]{auto r=Rectangle();r.mutable_path_mode()->set_mode("BAD");r.mutable_path_mode()->set_continuity_mode("DISCONTINUOUS");Require(server.Compute(r).error_code()==proto::INVALID_MODE_SET,"Invalid path mode accepted");});
  add("reeds_shepp",[&]{auto r=Rectangle();r.mutable_path_mode()->set_mode("REEDS_SHEPP");r.mutable_path_mode()->set_continuity_mode("DISCONTINUOUS");auto out=server.Compute(r);Success(out);Require(out.coverage_path().velocities_size()==out.nav_path().poses_size()&&out.coverage_path().is_backward_size()==out.nav_path().poses_size(),"Pose metadata length mismatch");});
  for(const std::string mode:{"TRAPEZOIDAL","BOUSTROPHEDON","NONE"})add("decomposition_"+mode,[&,mode]{auto r=Rectangle();r.set_generate_decomp(true);r.set_generate_path(false);r.mutable_decomp_mode()->set_mode(mode);Success(server.Compute(r));});
  add("tsp_start_pose",[&]{auto r=Rectangle();r.mutable_route_mode()->set_mode("TSP");r.mutable_route_mode()->set_tsp_d_tol(1e-4);r.mutable_route_mode()->set_tsp_redirect_swaths(true);r.set_use_start_pose(true);r.mutable_start_pose()->set_axis1(4);r.mutable_start_pose()->set_axis2(4);Success(server.Compute(r));});
  add("non_tsp_start_rejected",[&]{auto r=Rectangle();r.set_use_start_pose(true);Require(server.Compute(r).error_code()==proto::INVALID_REQUEST,"Ignored start pose silently");});
  add("headland_perimeter",[&]{auto r=Rectangle();r.set_generate_headland_swaths(true);Success(server.Compute(r));});
  add("headland_first",[&]{auto r=Rectangle();r.set_generate_headland_swaths(true);r.set_headland_first(true);Success(server.Compute(r));});
  add("headland_full_band",[&]{auto r=Rectangle();r.set_generate_headland_swaths(true);r.set_headland_full_coverage(true);r.mutable_headland_mode()->set_mode("CONSTANT");r.mutable_headland_mode()->set_width(6);Success(server.Compute(r));});
  add("gps_wrong_frame",[&]{auto r=Rectangle();r.set_coordinates_in_cartesian_frame(false);Require(server.Compute(r).error_code()==proto::INVALID_REQUEST,"Invalid GPS frame accepted");});
  add("metric_reference",[&]{auto r=Rectangle();for(auto& ring:*r.mutable_polygons())for(auto& p:*ring.mutable_coordinates()){p.set_axis1(p.axis1()+120);p.set_axis2(p.axis2()+240);}auto out=server.Compute(r);Success(out);for(const auto& p:out.nav_path().poses())Require(p.pose().position().x()>=120&&p.pose().position().y()>=240,"Reference point not restored");});
  add("segments_keep_geometry",[&]{auto out=server.Compute(Rectangle());Success(out);auto segments=BuildSegments(out,40,false);double length=0;for(const auto& s:segments){Require(s.path.poses_size()<=40,"Transport budget exceeded");length+=s.length;}double expected=0;for(const auto& s:out.coverage_path().states())expected+=s.len();Require(std::abs(length-expected)<1e-6,"Segmentation changed path length");});
  add("reverse_requires_contract",[&]{auto out=server.Compute(Rectangle());Success(out);out.mutable_coverage_path()->mutable_states(0)->set_direction(-1);bool rejected=false;try{BuildSegments(out,40,false);}catch(const CoverageException&){rejected=true;}Require(rejected,"Reverse direction lost");Require(!BuildSegments(out,40,true).empty(),"Reverse-capable segmentation failed");});
  for(const std::string mode:{"CENTER","OFFSET","ROWSARESWATHS"})add("rows_"+mode,[&,mode]{auto r=Rectangle();r.set_generate_headland(false);r.set_generate_path(false);r.mutable_row_swath_mode()->set_mode(mode);r.mutable_row_swath_mode()->set_offset(1);for(int i=0;i<3;++i){auto* row=r.add_rows();row->set_id(i);for(double x:{4.,36.}){auto* p=row->add_coordinates();p->set_axis1(x);p->set_axis2(5.+i*5);}}auto out=server.Compute(r);Success(out);Require(out.coverage_path().swaths_size()==(mode=="ROWSARESWATHS"?3:2),"Wrong row count");});
  add("bt_compute_approach_follow",[]{BT::BehaviorTreeFactory factory;RegisterCoverageNodes(factory);auto board=BT::Blackboard::create();auto ctx=std::make_shared<FakeExecution>();board->set<std::shared_ptr<Execution>>(kExecutionBlackboard,ctx);auto tree=factory.createTreeFromText("<root BTCPP_format='4'><BehaviorTree ID='Coverage'><Sequence><ComputeCoveragePath/><NavigateToCoverageStart/><FollowCoveragePath/></Sequence></BehaviorTree></root>",board);BT::NodeStatus s=BT::NodeStatus::RUNNING;for(int i=0;i<5&&s==BT::NodeStatus::RUNNING;++i)s=tree.tickOnce();Require(s==BT::NodeStatus::SUCCESS&&ctx->compute==1&&ctx->approach==1&&ctx->follow==3,"BT ordering/repetition wrong");});
  add("bt_failure_stops_motion",[]{BT::BehaviorTreeFactory factory;RegisterCoverageNodes(factory);auto board=BT::Blackboard::create();auto ctx=std::make_shared<FakeExecution>();ctx->fail=true;board->set<std::shared_ptr<Execution>>(kExecutionBlackboard,ctx);auto tree=factory.createTreeFromText("<root BTCPP_format='4'><BehaviorTree ID='Coverage'><Sequence><ComputeCoveragePath/><FollowCoveragePath/></Sequence></BehaviorTree></root>",board);Require(tree.tickOnce()==BT::NodeStatus::FAILURE&&ctx->follow==0,"Motion ran after failed plan");});
  add("bt_halt_cancels",[]{BT::BehaviorTreeFactory factory;RegisterCoverageNodes(factory);auto board=BT::Blackboard::create();auto ctx=std::make_shared<FakeExecution>();board->set<std::shared_ptr<Execution>>(kExecutionBlackboard,ctx);auto tree=factory.createTreeFromText("<root BTCPP_format='4'><BehaviorTree ID='Coverage'><FollowCoveragePath/></BehaviorTree></root>",board);Require(tree.tickOnce()==BT::NodeStatus::RUNNING,"Expected running");tree.haltTree();Require(ctx->cancel==1,"Halt did not cancel");});
  size_t passed=0;size_t selected=0;for(const auto& [name,test]:tests){const char* filter=std::getenv("COVERAGE_TEST_FILTER");if(filter&&name.find(filter)==std::string::npos)continue;++selected;try{test();++passed;std::cout<<"PASS "<<name<<'\n';}catch(const std::exception& e){std::cerr<<"FAIL "<<name<<": "<<e.what()<<'\n';}}
  std::cout<<passed<<'/'<<selected<<" coverage checks passed\n";
  if(argc>1){auto out=server.Compute(Rectangle(true));std::ofstream(argv[1])<<out.DebugString();}
  return passed==selected?0:1;
}
