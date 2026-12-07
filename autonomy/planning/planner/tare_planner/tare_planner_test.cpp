// Copyright 2026 The Openbot Authors.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
/**
 * @file tare_planner_test.cpp
 * @brief Ownership regressions for the FAR-backed TARE compatibility id.
 */
#include <automsgs/msgs/geometry_msgs/pose_stamped.pb.h>
#include <automsgs/msgs/nav_msgs/path.pb.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <vector>

#include "autonomy/planning/planner/tare_planner/exploration_path.hpp"
#include "autonomy/planning/planner/tare_planner/observation/lidar_depth_buffer.hpp"
#include "autonomy/planning/planner/tare_planner/observation/lidar_visibility_model.hpp"
#include "autonomy/planning/planner/tare_planner/observation/rolling_occupancy_grid.hpp"
#include "autonomy/planning/planner/tare_planner/routing/graph.hpp"
#include "autonomy/planning/planner/tare_planner/viewpoint/rolling_grid.hpp"
#include "autonomy/planning/planner/tare_planner/viewpoint/viewpoint_evaluator.hpp"
#include "autonomy/planning/planner/tare_planner/tare_planner.hpp"
#include "autonomy/planning/planner/far_planner/far_planner.hpp"
#include "autonomy/planning/proto/planning_options.pb.h"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {
namespace {

using automsgs::msgs::geometry_msgs::PoseStamped;
using automsgs::msgs::nav_msgs::Path;

/**
 * @brief Fail a regression without disabling checks in release builds.
 * @param[in] condition Invariant exercised by the test.
 * @param[in] message Failure diagnostic.
 */
void Require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

/**
 * @brief Verify that both planner IDs share exactly the same FAR owner.
 */
void SharesFAROwner() {
    proto::PlannerOptions options;
    auto far = std::make_shared<far_planner::FarPlanner>();
    TarePlanner tare(options, "tare", nullptr, far);
    Require(tare.SharedFarPlanner() == far,
            "TARE compatibility created a second route owner");
}

/**
 * @brief Verify that an unconfigured delegate clears stale outputs.
 */
void UnconfiguredDelegateClearsOutput() {
    proto::PlannerOptions options;
    auto far = std::make_shared<far_planner::FarPlanner>();
    TarePlanner tare(options, "tare", nullptr, far);
    PoseStamped start;
    PoseStamped goal;
    Path path;
    path.add_poses();
    const auto result =
        tare.CreatePlan(start, goal, path, [] { return false; });
    Require(result == static_cast<uint32>(
                          proto::PlannerResultCode::PLANNER_NOT_INITIALIZED),
            "TARE compatibility did not preserve FAR initialization status");
    Require(path.poses().empty(),
            "TARE compatibility retained stale output after route failure");
}

/**
 * @brief Verify that the retired lifecycle entry does not start planning.
 */
void ExplorationLifecycleIsRejected() {
    proto::PlannerOptions options;
    auto far = std::make_shared<far_planner::FarPlanner>();
    TarePlanner tare(options, "tare", nullptr, far);
    PoseStamped robot;
    Path path;
    path.add_poses();
    bool complete = true;
    bool cancel_called = false;
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
    const auto result =
        tare.CreateExplorationPlan(robot, std::nullopt, path, &complete, [&] {
            cancel_called = true;
            return false;
        });
#pragma GCC diagnostic pop
    Require(result == static_cast<uint32>(
                          proto::PlannerResultCode::PLANNER_INVALID_PLUGIN),
            "retired exploration lifecycle was not rejected");
    Require(path.poses().empty() && !complete && !cancel_called,
            "retired exploration lifecycle retained state or performed work");
}

/**
 * @brief Verify that configuration rejects a missing route owner.
 */
void RejectsMissingFAROwner() {
    bool threw = false;
    try {
        proto::PlannerOptions options;
        TarePlanner tare(options, "tare", nullptr,
                                 std::shared_ptr<far_planner::FarPlanner>{});
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    Require(threw, "TARE compatibility accepted a missing FAR owner");
}

/**
 * @brief Verify upstream waypoint semantics and native path exchange.
 */
void ExplorationPathNativeConversion() {
    ExplorationPath exploration;
    ExplorationNode first;
    Require(exploration.Append(first), "path accepts its first local node");

    ExplorationNode next = first;
    next.position.x() = .1;
    Require(!exploration.Append(next), "nearby node with the same role is suppressed");
    next.type = ExplorationNodeType::kGlobalViewpoint;
    next.global_subspace_index = 7;
    Require(exploration.Append(next), "a different nearby waypoint role is preserved");

    ExplorationNode home;
    home.type = ExplorationNodeType::kHome;
    home.position.z() = .3;
    ExplorationPath return_path;
    Require(return_path.Append(home), "home waypoint is accepted");
    exploration.Append(return_path);
    Require(std::abs(exploration.Length() - (.1 + std::hypot(.1, .3))) < 1e-12,
            "route length includes three-dimensional waypoint displacement");

    exploration.Reverse();
    Require(exploration.nodes().front().type == ExplorationNodeType::kHome &&
                exploration.nodes()[1].global_subspace_index == 7,
            "reverse preserves semantic roles and indices");

    automsgs::msgs::std_msgs::Header header;
    header.set_frame_id("map");
    header.mutable_stamp()->set_sec(7);
    auto native = exploration.ToPath(header);
    Require(native.poses_size() == 3 && native.header().frame_id() == "map" &&
                native.poses(0).header().stamp().sec() == 7 &&
                native.poses(0).pose().position().z() == .3 &&
                native.poses(1).pose().orientation().w() == 1,
            "native path preserves geometry and stamped frames without overloading orientation");

    ExplorationPath imported;
    Require(imported.FromPath(native) && imported.nodes().size() == 3 &&
                imported.nodes().front().type == ExplorationNodeType::kLocalViaPoint,
            "native import preserves order but carries no exploration-only roles");
    native.mutable_poses(1)->mutable_header()->set_frame_id("odom");
    Require(!imported.FromPath(native) && imported.nodes().size() == 3,
            "mixed frames are rejected without clearing an accepted path");
    native.mutable_poses(1)->mutable_header()->set_frame_id("map");
    native.mutable_poses(1)->mutable_pose()->mutable_position()->set_x(
        std::numeric_limits<double>::quiet_NaN());
    Require(!imported.FromPath(native) && imported.nodes().size() == 3,
            "nonfinite positions are rejected without clearing an accepted path");
}

/**
 * @brief Check signed three-axis rolls against direct overlap enumeration.
 */
void RollingGridPreservesOverlap() {
    const Eigen::Vector3i dimensions{4, 3, 2};
    const std::vector<Eigen::Vector3i> shifts{
        {1, -1, 0}, {-2, 1, -1}, {0, 0, 0}, {4, 0, 0},
        {0, std::numeric_limits<int>::min(), 0},
    };
    for (const auto& shift : shifts) {
        RollingGrid grid(dimensions);
        auto entering = grid.Entering(shift);
        auto leaving = grid.Leaving(shift);
        std::sort(entering.begin(), entering.end());
        std::sort(leaving.begin(), leaving.end());
        grid.Roll(shift);
        std::vector<std::size_t> expected_entering;
        std::vector<std::size_t> expected_leaving;
        for (int x = 0; x < dimensions.x(); ++x) {
            for (int y = 0; y < dimensions.y(); ++y) {
                for (int z = 0; z < dimensions.z(); ++z) {
                    const Eigen::Vector3i index{x, y, z};
                    const auto old_slot = RollingGrid::LinearIndex(index, dimensions);
                    const Eigen::Matrix<std::int64_t, 3, 1> new_coordinate =
                        index.cast<std::int64_t>() + shift.cast<std::int64_t>();
                    const Eigen::Matrix<std::int64_t, 3, 1> old_coordinate =
                        index.cast<std::int64_t>() - shift.cast<std::int64_t>();
                    if ((old_coordinate.array() < 0).any() ||
                        (old_coordinate.array() >= dimensions.cast<std::int64_t>().array()).any()) {
                        expected_entering.push_back(old_slot);
                    }
                    if ((new_coordinate.array() < 0).any() ||
                        (new_coordinate.array() >= dimensions.cast<std::int64_t>().array()).any()) {
                        expected_leaving.push_back(old_slot);
                    } else {
                        Require(grid.Slot(new_coordinate.cast<int>()) == old_slot,
                                "overlapping cells must retain their physical slots");
                    }
                    const auto slot = grid.Slot(index);
                    const auto inverse = slot ? grid.LogicalIndex(*slot) : std::nullopt;
                    Require(inverse && (inverse->array() == index.array()).all(),
                            "logical and physical indices must round-trip");
                }
            }
        }
        Require(entering == expected_entering && leaving == expected_leaving,
                "exposed slabs must cover all and only the changed logical cells");
    }
}

/**
 * @brief Verify exact directed distances under ordinary and sub-geometric weights.
 */
void DirectedGraphFindsCheapestRoute() {
    Graph graph;
    const auto start = graph.AddNode({0, 0, 0});
    const auto detour = graph.AddNode({100, 0, 0});
    const auto goal = graph.AddNode({1, 0, 0});
    Require(graph.AddOneWayEdge(start, goal, 5) &&
                graph.AddOneWayEdge(start, detour, 1) &&
                graph.AddOneWayEdge(detour, goal, 1),
            "valid directed edges are accepted");
    Require(!graph.AddOneWayEdge(goal, start, -1), "negative edges are rejected");

    std::vector<std::size_t> path;
    Require(graph.ShortestPath(start, goal, &path) == 2 &&
                path == std::vector<std::size_t>{start, detour, goal},
            "sub-geometric weights must not bias the search toward the direct edge");
    Require(!graph.ShortestPath(goal, start, &path) && path.empty(),
            "a directed path cannot be reversed and an unreachable query clears output");
    Require(graph.AddOneWayEdge(goal, start, 10000) &&
                graph.ShortestPath(goal, start) == 10000,
            "finite lengths beyond the upstream sentinel remain reachable");
}

/**
 * @brief Preserve occlusion, upstream ray tie order and overlap during rolls.
 */
void RollingOccupancyPreservesOcclusion() {
    using Cell = RollingOccupancyGrid::Cell;
    RollingOccupancyGrid occupancy({5, 5, 5});
    occupancy.Update({0, 0, 0}, {{4, 0, 0}, {2, 0, 0}, {2, 0, 0}});
    Require(occupancy.At({1, 0, 0}) == Cell::kFree &&
                occupancy.At({2, 0, 0}) == Cell::kOccupied &&
                occupancy.At({3, 0, 0}) == Cell::kUnknown &&
                occupancy.At({4, 0, 0}) == Cell::kOccupied,
            "a return behind another hit must not carve through it");
    occupancy.Update({0, 0, 0}, {{2, 2, 2}});
    Require(occupancy.At({0, 0, 1}) == Cell::kFree &&
                occupancy.At({0, 1, 1}) == Cell::kFree &&
                occupancy.At({1, 0, 0}) == Cell::kFree &&
                occupancy.At({0, 1, 0}) == Cell::kUnknown &&
                occupancy.At({1, 1, 1}) == Cell::kFree,
            "simultaneous crossings must step through z, y, x");
    occupancy.Roll({1, 0, 0});
    Require(occupancy.At({0, 0, 0}) == Cell::kUnknown &&
                occupancy.At({1, 0, 0}) == Cell::kFree &&
                occupancy.At({3, 0, 0}) == Cell::kOccupied,
            "rolling must clear reused slots and retain overlapping cells");
    occupancy.Update({-1, 0, 0}, {{0, 4, 0}, {5, 0, 0}});
    Require(occupancy.At({0, 4, 0}) == Cell::kOccupied &&
                occupancy.At({0, 3, 0}) == Cell::kUnknown &&
                !occupancy.At({5, 0, 0}),
            "an out-of-window origin must publish hits without clearing rays");
    occupancy.Roll({-5, 0, 0});
    Require(occupancy.At({3, 0, 0}) == Cell::kUnknown &&
                occupancy.At({0, 4, 0}) == Cell::kUnknown,
            "a nonoverlapping roll must discard all prior evidence");
}

/**
 * @brief Ensure nearest depth wins and the occlusion tolerance is strict.
 */
void LidarDepthBufferUsesNearestReturn() {
    LidarDepthBuffer depth(.1);
    Require(depth.Visible({8, 0, 0}, .25) == true,
            "a missing bin should permit an upstream coverage prediction");
    depth.AddReturn({6, 0, 0});
    depth.AddReturn({5, 0, 0});
    depth.AddReturn({7, 0, 0});
    Require(depth.Visible({5.125, 0, 0}, .25) == true &&
                depth.Visible({5.25, 0, 0}, .25) == false &&
                depth.Visible({8, 0, 0}, .25) == false,
            "nearest return or strict depth threshold differs from TARE");
    Require(depth.Visible({0, 8, 0}, .25) == true &&
                !depth.Visible({0, 0, 8}, .25),
            "an unrelated azimuth or an unsupported elevation was occluded");
}

/**
 * @brief Check three-dimensional occlusion through the normal evaluator API.
 */
void MeasuredLidarOcclusionUsesCandidateFloor() {
    auto grid = std::make_shared<autonomy::navigation::GridMap>(12, 3, 1.0);
    grid->Fill({autonomy::navigation::CellState::kFree, 2.0});
    auto volume = std::make_shared<perception::ObservedVolumeView>();
    volume->map_epoch = 1;
    volume->geometry_revision = 2;
    volume->frame_id = "map";
    volume->origin = {0.4, 0.4, 2.4};
    volume->dimensions = {60, 15, 10};
    volume->resolution = .2;
    volume->mapping_synchronized = true;
    volume->voxels = std::make_shared<const std::vector<perception::ObservedVoxel>>(
        std::vector<perception::ObservedVoxel>{
            {{25, 0, 0}, perception::ObservedVoxelState::kOccupied}});

    MapReadView map;
    map.map_epoch = volume->map_epoch;
    map.geometry_revision = volume->geometry_revision;
    map.frame_id = volume->frame_id;
    map.grid = grid;
    map.observed_volume = volume;

    perception::RigidTransform base_from_lidar;
    base_from_lidar.translation.z = .5;
    const ViewpointEvaluator evaluator({std::make_shared<LidarVisibilityModel>(
        std::vector<perception::Vec3>{{1, 0, 0}}, .05, .1, 10,
        base_from_lidar)});
    CoverageState coverage;
    coverage.Reset(map.map_epoch);
    CoverageUnit unit;
    unit.id = {8, 0, 2, 0, CoverageKind::kFrontier};
    unit.center = {8.5, .5, 2.5};
    coverage.Upsert(unit);

    const Pose2d viewpoint{.5, .5, 0};
    const auto lidar = perception::Mask(perception::SensorKind::kLidar);
    Require(evaluator.Predict(viewpoint, coverage, map, lidar).empty(),
            "a measured obstacle at LiDAR height must veto this prediction");
    ++map.geometry_revision;
    Require(evaluator.Predict(viewpoint, coverage, map, lidar).size() == 1,
            "stale volume must not override the planar visibility result");
    Require(coverage.PendingCount() == 1,
            "predicted visibility must not confirm a measured requirement");
}

}  // namespace
}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

int main() {
    autonomy::planning::planner::tare_planner::SharesFAROwner();
    autonomy::planning::planner::tare_planner::
        UnconfiguredDelegateClearsOutput();
    autonomy::planning::planner::tare_planner::
        ExplorationLifecycleIsRejected();
    autonomy::planning::planner::tare_planner::RejectsMissingFAROwner();
    autonomy::planning::planner::tare_planner::ExplorationPathNativeConversion();
    autonomy::planning::planner::tare_planner::RollingGridPreservesOverlap();
    autonomy::planning::planner::tare_planner::DirectedGraphFindsCheapestRoute();
    autonomy::planning::planner::tare_planner::
        RollingOccupancyPreservesOcclusion();
    autonomy::planning::planner::tare_planner::LidarDepthBufferUsesNearestReturn();
    autonomy::planning::planner::tare_planner::MeasuredLidarOcclusionUsesCandidateFloor();
    return 0;
}
