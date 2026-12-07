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
 * @file native_route_protocol.hpp
 * @brief Lossless graph evidence conversion using the existing automsgs GetPlan service.
 */
#pragma once

#include <cmath>
#include <cstddef>
#include <optional>
#include <string>
#include <automsgs/msgs/nav_msgs/path.pb.h>
#include <automsgs/srvs/get_plan.pb.h>
#include "autonomy/planning/planner/far_planner/route_planner.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @brief Canonical route endpoint service; distinct from the navigation action.
 */
inline constexpr char kGetPlanServiceName[] = "/get_plan";

/**
 * @brief Encode a planar pose as native PoseStamped.
 * @param[in] pose Position and yaw in the given frame.
 * @param[in] frame Frame ID placed in the output header.
 * @return Native PoseStamped with a yaw quaternion.
 */
inline automsgs::msgs::geometry_msgs::PoseStamped RoutePose(const Pose2d& pose,
                                                          const std::string& frame) {
    automsgs::msgs::geometry_msgs::PoseStamped result;
    result.mutable_header()->set_frame_id(frame);
    result.mutable_pose()->mutable_position()->set_x(pose.x);
    result.mutable_pose()->mutable_position()->set_y(pose.y);
    result.mutable_pose()->mutable_orientation()->set_z(std::sin(pose.yaw / 2));
    result.mutable_pose()->mutable_orientation()->set_w(std::cos(pose.yaw / 2));
    return result;
}

/**
 * @brief Encode a route with native headers and the actual planned endpoint.
 * @param[in] route Route with map frame, poses and goal adjustment state.
 * @param[in] start Original stamped start, used for header and start height.
 * @param[in] goal Original goal pose, used when the goal was not adjusted.
 * @return Native Path with tangent orientations on intermediate segments.
 */
inline automsgs::msgs::nav_msgs::Path EncodeRoutePath(
    const FarRoute& route, const automsgs::msgs::geometry_msgs::PoseStamped& start,
    const automsgs::msgs::geometry_msgs::PoseStamped& goal) {
    automsgs::msgs::nav_msgs::Path result;
    *result.mutable_header() = start.header();
    result.mutable_header()->set_frame_id(route.path.frame_id);
    for (std::size_t i = 0; i < route.path.poses.size(); ++i) {
        auto point = route.path.poses[i];
        if (i + 1 < route.path.poses.size()) {
            const auto& next = route.path.poses[i + 1];
            point.yaw = std::atan2(next.y - point.y, next.x - point.x);
        }
        auto* pose = result.add_poses();
        *pose = RoutePose(point, route.path.frame_id);
        *pose->mutable_header() = result.header();
        pose->mutable_pose()->mutable_position()->set_z(start.pose().position().z());
    }
    if (result.poses_size() == 0) return result;

    *result.mutable_poses(0)->mutable_pose() = start.pose();
    auto* endpoint = result.mutable_poses(result.poses_size() - 1)->mutable_pose();
    if (route.goal_adjusted) {
        *endpoint = RoutePose(route.goal_pose, route.path.frame_id).pose();
        endpoint->mutable_position()->set_z(start.pose().position().z());
    } else {
        *endpoint = goal.pose();
    }
    return result;
}

/**
 * @brief Encode the independent source sequence prefixes.
 * @param[in] cut Source bit mask and per-sensor sequences.
 * @param[out] result Non-null native observation-prefix message to populate.
 */
inline void EncodePrefix(const perception::ObservationCut& cut,
                         automsgs::srvs::GetPlan::ObservationPrefix* result) {
    result->set_present(cut.present);
    result->set_lidar_sequence(cut.sequence[0]);
    result->set_rgbd_sequence(cut.sequence[1]);
}

/**
 * @brief Validate and decode independent source sequence prefixes.
 * @param[in] value Native observation-prefix message.
 * @return Decoded prefix, or std::nullopt for unsupported bits or inconsistent absent sequences.
 */
inline std::optional<perception::ObservationCut> DecodePrefix(
    const automsgs::srvs::GetPlan::ObservationPrefix& value) {
    if (value.present() > 3 || (!(value.present() & 1) && value.lidar_sequence()) ||
        (!(value.present() & 2) && value.rgbd_sequence())) return {};
    perception::ObservationCut result;
    result.present = static_cast<perception::SensorMask>(value.present());
    result.sequence = {value.lidar_sequence(), value.rgbd_sequence()};
    return result;
}

/**
 * @brief Encode the provenance of the graph used for a route.
 * @param[in] evidence Snapshot frame, versions and independent observation prefixes.
 * @param[out] result Non-null native graph-evidence message to populate.
 */
inline void EncodeEvidence(const FarMapEvidence& evidence,
                          automsgs::srvs::GetPlan::GraphEvidence* result) {
    result->set_frame_id(evidence.frame_id);
    result->set_map_epoch(evidence.map_epoch);
    result->set_geometry_revision(evidence.geometry_revision);
    result->set_observation_watermark(evidence.watermark);
    EncodePrefix(evidence.observation_cut, result->mutable_observation_cut());
    EncodePrefix(evidence.observation_baseline, result->mutable_observation_baseline());
    result->set_observation_recovery_generation(evidence.observation_recovery_generation);
}

/**
 * @brief Decode graph provenance and validate the recovery baseline.
 * @param[in] value Native graph-evidence message.
 * @return Decoded evidence, or std::nullopt for missing versions or inconsistent prefixes.
 */
inline std::optional<FarMapEvidence> DecodeEvidence(
    const automsgs::srvs::GetPlan::GraphEvidence& value) {
    const auto cut = DecodePrefix(value.observation_cut());
    const auto baseline = DecodePrefix(value.observation_baseline());
    if (value.frame_id().empty() || !value.map_epoch() || !value.geometry_revision() ||
        !value.has_observation_cut() || !value.has_observation_baseline() ||
        !cut || !baseline || !cut->Covers(*baseline) ||
        (baseline->present && !value.observation_recovery_generation())) return {};
    return FarMapEvidence{value.map_epoch(), value.geometry_revision(),
        value.observation_watermark(), *cut, *baseline,
        value.observation_recovery_generation(), value.frame_id()};
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
