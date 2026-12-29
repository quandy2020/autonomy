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
 * @file route_protocol.cpp
 * @brief GetPlan pose, path and graph-evidence conversion.
 */
#include "autonomy/planning/planner/far_planner/route_protocol.hpp"

#include <cmath>
#include <cstddef>

#include "Eigen/Geometry"
#include "autonomy/common/math/so3.hpp"
#include "autonomy/common/math/vec2d.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

automsgs::msgs::geometry_msgs::PoseStamped RouteProtocol::RoutePose(const autonomy::navigation::Pose2d& pose,
                                                    const std::string& frame) {
    automsgs::msgs::geometry_msgs::PoseStamped result;
    result.mutable_header()->set_frame_id(frame);
    result.mutable_pose()->mutable_position()->set_x(pose.x);
    result.mutable_pose()->mutable_position()->set_y(pose.y);
    result.mutable_pose()->mutable_orientation()->set_z(std::sin(pose.yaw / 2));
    result.mutable_pose()->mutable_orientation()->set_w(std::cos(pose.yaw / 2));
    return result;
}

autonomy::navigation::Pose2d RouteProtocol::PlanarPose(const automsgs::msgs::geometry_msgs::PoseStamped& pose) {
    const auto& p = pose.pose().position();
    const auto& q = pose.pose().orientation();
    const double norm = q.x() * q.x() + q.y() * q.y() + q.z() * q.z() + q.w() * q.w();
    if (!(norm > 1e-12)) return {p.x(), p.y(), 0.0};
    const autonomy::common::math::SO3d rotation(
        Eigen::Quaterniond(q.w(), q.x(), q.y(), q.z()));
    return {p.x(), p.y(),
            autonomy::common::math::RotationMatrixToRollPitchYaw(rotation.Matrix()).z()};
}

autonomy::navigation::Pose2d RouteProtocol::PathPose(const automsgs::msgs::nav_msgs::Path& path, int index) {
    return RouteProtocol::PlanarPose(path.poses(index));
}

std::vector<autonomy::navigation::Pose2d> RouteProtocol::PathPoses(const automsgs::msgs::nav_msgs::Path& path) {
    std::vector<autonomy::navigation::Pose2d> poses;
    poses.reserve(static_cast<std::size_t>(path.poses_size()));
    for (const auto& pose : path.poses()) poses.push_back(RouteProtocol::PlanarPose(pose));
    return poses;
}

std::string RouteProtocol::PathFrame(const automsgs::msgs::nav_msgs::Path& path) {
    return path.header().frame_id();
}

void RouteProtocol::AppendPathPose(automsgs::msgs::nav_msgs::Path* path, const autonomy::navigation::Pose2d& pose,
                    const std::string& frame, double z) {
    if (!path) return;
    auto* stamped = path->add_poses();
    *stamped = RouteProtocol::RoutePose(pose, frame);
    stamped->mutable_pose()->mutable_position()->set_z(z);
}

autonomy::navigation::Path RouteProtocol::ToNavigationPath(const automsgs::msgs::nav_msgs::Path& path) {
    autonomy::navigation::Path result;
    result.frame_id = path.header().frame_id();
    result.poses.reserve(static_cast<std::size_t>(path.poses_size()));
    for (const auto& pose : path.poses()) result.poses.push_back(RouteProtocol::PlanarPose(pose));
    return result;
}

automsgs::msgs::nav_msgs::Path RouteProtocol::EncodeRoutePath(
    const FarRoute& route, const automsgs::msgs::geometry_msgs::PoseStamped& start,
    const automsgs::msgs::geometry_msgs::PoseStamped& goal) {
    automsgs::msgs::nav_msgs::Path result = route.path;
    *result.mutable_header() = start.header();
    result.mutable_header()->set_frame_id(route.path.header().frame_id());
    for (int i = 0; i < result.poses_size(); ++i) {
        auto* pose = result.mutable_poses(i);
        *pose->mutable_header() = result.header();
        if (i + 1 < result.poses_size()) {
            const auto from = RouteProtocol::PathPose(result, i);
            const auto to = RouteProtocol::PathPose(result, i + 1);
            *pose = RouteProtocol::RoutePose(
                {from.x, from.y, autonomy::common::math::Vec2d(to.x - from.x, to.y - from.y).Angle()},
                              result.header().frame_id());
            *pose->mutable_header() = result.header();
        }
        pose->mutable_pose()->mutable_position()->set_z(start.pose().position().z());
    }
    if (result.poses_size() == 0) return result;

    *result.mutable_poses(0)->mutable_pose() = start.pose();
    auto* endpoint = result.mutable_poses(result.poses_size() - 1)->mutable_pose();
    if (route.goal_adjusted) {
        *endpoint = route.goal_pose.pose();
        endpoint->mutable_position()->set_z(start.pose().position().z());
    } else {
        *endpoint = goal.pose();
    }
    return result;
}

void RouteProtocol::EncodePrefix(const perception::ObservationCut& cut, ObservationPrefix* result) {
    result->set_present(cut.present);
    result->set_lidar_sequence(cut.sequence[0]);
    result->set_rgbd_sequence(cut.sequence[1]);
}

std::optional<perception::ObservationCut> RouteProtocol::DecodePrefix(const ObservationPrefix& value) {
    if (value.present() > 3 || (!(value.present() & 1) && value.lidar_sequence()) ||
        (!(value.present() & 2) && value.rgbd_sequence())) {
        return {};
    }
    perception::ObservationCut result;
    result.present = static_cast<perception::SensorMask>(value.present());
    result.sequence = {value.lidar_sequence(), value.rgbd_sequence()};
    return result;
}

std::optional<perception::ObservationCut> RouteProtocol::EvidenceCut(const GraphEvidence& evidence) {
    return RouteProtocol::DecodePrefix(evidence.observation_cut());
}

std::optional<perception::ObservationCut> RouteProtocol::EvidenceBaseline(const GraphEvidence& evidence) {
    return RouteProtocol::DecodePrefix(evidence.observation_baseline());
}

void RouteProtocol::EncodeEvidence(const GraphEvidence& evidence, GraphEvidence* result) {
    if (result) *result = evidence;
}

std::optional<GraphEvidence> RouteProtocol::DecodeEvidence(const GraphEvidence& value) {
    const auto cut = RouteProtocol::DecodePrefix(value.observation_cut());
    const auto baseline = RouteProtocol::DecodePrefix(value.observation_baseline());
    if (value.frame_id().empty() || !value.map_epoch() || !value.geometry_revision() ||
        !value.has_observation_cut() || !value.has_observation_baseline() ||
        !cut || !baseline || !cut->Covers(*baseline) ||
        (baseline->present && !value.observation_recovery_generation())) {
        return {};
    }
    return value;
}

GraphEvidence RouteProtocol::MakeGraphEvidence(const perception::MapReadView& map) {
    GraphEvidence evidence;
    evidence.set_frame_id(map.frame_id);
    evidence.set_map_epoch(map.map_epoch);
    evidence.set_geometry_revision(map.geometry_revision);
    evidence.set_observation_watermark(map.observation_watermark);
    RouteProtocol::EncodePrefix(map.observation_cut, evidence.mutable_observation_cut());
    RouteProtocol::EncodePrefix(map.observation_baseline, evidence.mutable_observation_baseline());
    evidence.set_observation_recovery_generation(map.observation_recovery_generation);
    return evidence;
}

bool RouteProtocol::EvidenceMatchesMap(const GraphEvidence& evidence, const perception::MapReadView& map) {
    const auto cut = RouteProtocol::DecodePrefix(evidence.observation_cut());
    const auto baseline = RouteProtocol::DecodePrefix(evidence.observation_baseline());
    return cut && baseline && evidence.frame_id() == map.frame_id &&
           evidence.map_epoch() == map.map_epoch &&
           evidence.geometry_revision() == map.geometry_revision &&
           *cut == map.observation_cut && *baseline == map.observation_baseline &&
           evidence.observation_recovery_generation() == map.observation_recovery_generation;
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
