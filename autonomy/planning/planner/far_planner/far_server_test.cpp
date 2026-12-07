/*
 * Copyright 2026 The Openbot Authors (duyongquan)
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
 * @file far_server_test.cpp
 * @brief Exercise native server alias resolution, settings and shared graph
 * ownership.
 * @details Uses the actual Costmap and PlannerServer without a substitute
 * plugin factory.
 */
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

#include "autonomy/map/costmap_2d/cost_values.hpp"
#include "autonomy/planning/planner/tare_planner/tare_planner.hpp"
#include "autonomy/planning/planner/far_planner/far_planner.hpp"
#include "autonomy/planning/planner_server.hpp"
#include "autonomy/task/exploration/integration/far_path_provider.hpp"

namespace {
namespace far_planner = autonomy::planning::planner::far_planner;
namespace proto = autonomy::planning::proto;
using Pose = automsgs::msgs::geometry_msgs::PoseStamped;

/** @brief Fail the native regression immediately when a contract is violated.
 */
void Require(bool result, const char* reason) {
    if (!result)
        throw std::runtime_error(reason);
}

/** @brief Construct a planar native goal in the configured global coordinate
 * frame. */
Pose At(double x, double y, double yaw = 0) {
    Pose pose;
    pose.mutable_header()->set_frame_id("map");
    pose.mutable_pose()->mutable_position()->set_x(x);
    pose.mutable_pose()->mutable_position()->set_y(y);
    pose.mutable_pose()->mutable_orientation()->set_z(std::sin(yaw / 2));
    pose.mutable_pose()->mutable_orientation()->set_w(std::cos(yaw / 2));
    return pose;
}

/** @brief Preserve explicit zero options and reject invalid capacity/geometry.
 */
void SettingsContract() {
    proto::FarPlannerOptions options;
    auto settings = far_planner::ReadFarPlannerSettings(options);
    Require(settings.maximum_nodes == 4096 && settings.maximum_cells == 2000000,
            "unset protobuf capacities retain documented defaults");
    options.set_horizontal_margin(0);
    options.set_vertical_margin(0);
    settings = far_planner::ReadFarPlannerSettings(options);
    Require(settings.safety.horizontal_margin == 0 &&
                settings.safety.vertical_margin == 0,
            "explicit zero clearance is not confused with an omitted field");
    options.set_maximum_nodes(0);
    bool rejected = false;
    try {
        (void)far_planner::ReadFarPlannerSettings(options);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    Require(rejected, "zero graph capacity must be rejected");
    options.set_maximum_nodes(1);
    options.set_horizontal_margin(std::numeric_limits<double>::quiet_NaN());
    rejected = false;
    try {
        (void)far_planner::ReadFarPlannerSettings(options);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    Require(rejected,
            "nonfinite safety settings must be rejected before planning");
}

/** @brief Verify that server ids construct configured Vista objects with one
 * reusable graph. */
void ServerContract() {
    proto::PlannerOptions options;
    options.add_planner_plugins("far_planner");
    options.add_planner_plugins("secondary:FarPlanner");
    options.add_planner_plugins("tare_planner");
    options.add_planner_plugins("legacy_tare:tare_explorer");
    options.set_default_planner_id("far_planner");
    options.mutable_tare_planner()->set_far_planner_id("far_planner");
    options.mutable_far_planner()->set_horizontal_margin(0);
    options.mutable_far_planner()->set_maximum_nodes(1);
    auto* map_options = options.mutable_costmap();
    map_options->set_enabled(true);
    map_options->set_name("far_test_costmap");
    map_options->set_frame_id("map");
    map_options->set_resolution(.2);
    map_options->set_width(8);
    map_options->set_height(6);
    map_options->set_robot_radius(.1);
    map_options->add_plugins("none");

    autonomy::planning::PlannerServer server(options);
    auto primary =
        std::dynamic_pointer_cast<far_planner::FarPlanner>(server.GetPlanner());
    auto secondary = std::dynamic_pointer_cast<far_planner::FarPlanner>(
        server.GetPlanner("secondary"));
    Require(primary && secondary && primary != secondary,
            "alias and id:class entries create distinct configured native "
            "instances");
    Require(primary == server.GetPlanner("far_planner") &&
                !server.GetPlanner("missing"),
            "shared access returns the actual configured registry object");
    const auto tare = std::dynamic_pointer_cast<
        autonomy::planning::planner::tare_planner::TarePlanner>(
        server.GetPlanner("tare_planner"));
    Require(tare && tare->SharedFarPlanner() == primary,
            "TARE id does not retain the explicitly selected Vista owner");
    const auto legacy_tare = std::dynamic_pointer_cast<
        autonomy::planning::planner::tare_planner::TarePlanner>(
        server.GetPlanner("legacy_tare"));
    Require(legacy_tare && legacy_tare->SharedFarPlanner() == primary,
            "the legacy plugin name resolves to the same FAR owner");
    Require(tare->SharedFarPlanner() != secondary,
            "TARE id accidentally collapsed distinct Vista plugin instances");
    auto routes = primary->SharedRoutePlanner();
    Require(routes != nullptr,
            "server constructor initializes the Vista graph");
    autonomy::task::exploration::FarPathProvider provider(routes);
    Require(provider.planner() == primary->SharedRoutePlanner(),
            "exploration and navigation hold exactly the same route graph");

    auto* map = server.GetCostmapWrapper()->getCostmap();
    map->resetMapToValue(0, 0, map->getSizeInCellsX(), map->getSizeInCellsY(),
                         autonomy::map::costmap_2d::FREE_SPACE);
    const auto start = At(1, 1, -.2), goal = At(5, 1, .7);
    const auto path =
        server.GetPlan(start, goal, "far_planner", [] { return false; });
    Require(path.poses_size() >= 2 && path.header().frame_id() == "map",
            "native server returns a real protobuf path through Vista");
    Require(path.poses(0).pose().SerializeAsString() ==
                    start.pose().SerializeAsString() &&
                path.poses(path.poses_size() - 1).pose().SerializeAsString() ==
                    goal.pose().SerializeAsString(),
            "native server preserves exact Vista endpoints");
    const auto tare_path =
        server.GetPlan(start, goal, "tare_planner", [] { return false; });
    Require(tare_path.poses_size() >= 2 &&
                tare_path.poses(0).pose().SerializeAsString() ==
                    start.pose().SerializeAsString() &&
                tare_path.poses(tare_path.poses_size() - 1)
                        .pose()
                        .SerializeAsString() == goal.pose().SerializeAsString(),
            "TARE id does not preserve exact Vista-delegated endpoints");
    Require(primary->LastRoute() && !primary->LastRoute()->execution_verified,
            "global planning success does not manufacture execution safety");
    const auto snapshot = primary->LatestMapView();
    Require(snapshot && !snapshot->has_height_evidence &&
                !snapshot->mapping_synchronized,
            "server integration cannot manufacture height or upstream fusion "
            "evidence");
}
}  // namespace

/**
 * @brief Run settings and full native PlannerServer regression contracts.
 */
int main() {
    try {
        SettingsContract();
        std::cout << "PASS native_far_planner_settings\n";
        ServerContract();
        std::cout << "PASS native_far_planner_server\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "FAIL native_far_planner_server: " << error.what() << '\n';
        return 1;
    }
}
