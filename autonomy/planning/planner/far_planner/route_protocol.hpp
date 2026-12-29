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
 * @file route_protocol.hpp
 * @brief Lossless graph evidence conversion using the existing automsgs GetPlan service.
 */
#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_ROUTE_PROTOCOL_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_ROUTE_PROTOCOL_HPP_

#include <optional>
#include <string>
#include <vector>

#include <automsgs/msgs/geometry_msgs/pose_stamped.pb.h>
#include <automsgs/msgs/nav_msgs/path.pb.h>
#include <automsgs/srvs/get_plan.pb.h>

#include "autonomy/common/navigation/types.hpp"
#include "autonomy/common/observation/data/map_reader.hpp"
#include "autonomy/planning/planner/far_planner/route_planner.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

inline constexpr char kGetPlanServiceName[] = "/get_plan";

using GraphEvidence = automsgs::srvs::GetPlan::GraphEvidence;
using ObservationPrefix = automsgs::srvs::GetPlan::ObservationPrefix;

/**
 * @class autonomy::planning::planner::far_planner::RouteProtocol
 * @brief Converts native poses, paths, and GetPlan graph evidence.
 *
 * All methods are static. Decode helpers return empty optionals when a
 * payload is incomplete or internally inconsistent.
 */
class RouteProtocol {
public:
    /**
     * @brief Build a PoseStamped from a planar pose.
     * @param[in] pose Planar pose with yaw.
     * @param[in] frame Frame id written into the header.
     * @return PoseStamped whose orientation encodes @p pose.yaw.
     */
    static automsgs::msgs::geometry_msgs::PoseStamped RoutePose(
        const autonomy::navigation::Pose2d& pose, const std::string& frame);

    /**
     * @brief Extract a planar pose from a PoseStamped.
     *
     * A near-zero quaternion yields yaw 0.
     *
     * @param[in] pose Source PoseStamped.
     * @return Planar pose using x, y, and yaw.
     */
    static autonomy::navigation::Pose2d PlanarPose(
        const automsgs::msgs::geometry_msgs::PoseStamped& pose);

    /**
     * @brief Read one path pose as a planar pose.
     * @param[in] path Source path.
     * @param[in] index Pose index.
     * @return Planar pose at @p index.
     */
    static autonomy::navigation::Pose2d PathPose(const automsgs::msgs::nav_msgs::Path& path,
                                                 int index);

    /**
     * @brief Convert every path pose to a planar pose.
     * @param[in] path Source path.
     * @return Planar poses in path order.
     */
    static std::vector<autonomy::navigation::Pose2d> PathPoses(
        const automsgs::msgs::nav_msgs::Path& path);

    /**
     * @brief Read the path header frame id.
     * @param[in] path Source path.
     * @return Frame id, possibly empty.
     */
    static std::string PathFrame(const automsgs::msgs::nav_msgs::Path& path);

    /**
     * @brief Append a planar pose to a path.
     * @param[in,out] path Destination path; ignored when null.
     * @param[in] pose Planar pose to append.
     * @param[in] frame Frame id written into the pose header.
     * @param[in] z Height written into the pose position.
     */
    static void AppendPathPose(automsgs::msgs::nav_msgs::Path* path,
                               const autonomy::navigation::Pose2d& pose, const std::string& frame,
                               double z = 0.0);

    /**
     * @brief Convert a nav_msgs/Path into a native navigation path.
     * @param[in] path Source path.
     * @return Native path with the same frame and planar poses.
     */
    static autonomy::navigation::Path ToNavigationPath(const automsgs::msgs::nav_msgs::Path& path);

    /**
     * @brief Rewrite a FarRoute path for PlannerServer CreatePlan output.
     *
     * Intermediate yaws follow each segment. The first pose keeps @p start.
     * The last pose keeps @p goal unless the route goal was adjusted.
     *
     * @param[in] route Planned native route.
     * @param[in] start Requested start pose.
     * @param[in] goal Requested goal pose.
     * @return Path whose headers match @p start and whose height is start z.
     */
    static automsgs::msgs::nav_msgs::Path EncodeRoutePath(
        const FarRoute& route, const automsgs::msgs::geometry_msgs::PoseStamped& start,
        const automsgs::msgs::geometry_msgs::PoseStamped& goal);

    /**
     * @brief Write an observation cut into a GetPlan prefix.
     * @param[in] cut Native observation cut.
     * @param[out] result Destination prefix; ignored when null is not possible
     *        because the caller must pass a valid pointer.
     */
    static void EncodePrefix(const perception::ObservationCut& cut, ObservationPrefix* result);

    /**
     * @brief Decode a GetPlan prefix into an observation cut.
     * @param[in] value Encoded prefix.
     * @return Decoded cut, or empty when the prefix is inconsistent.
     */
    static std::optional<perception::ObservationCut> DecodePrefix(const ObservationPrefix& value);

    /** @brief Decode the observation cut stored in graph evidence. */
    static std::optional<perception::ObservationCut> EvidenceCut(const GraphEvidence& evidence);

    /** @brief Decode the observation baseline stored in graph evidence. */
    static std::optional<perception::ObservationCut> EvidenceBaseline(const GraphEvidence& evidence);

    /**
     * @brief Copy graph evidence.
     * @param[in] evidence Source evidence.
     * @param[out] result Destination; ignored when null.
     */
    static void EncodeEvidence(const GraphEvidence& evidence, GraphEvidence* result);

    /**
     * @brief Validate and return graph evidence.
     * @param[in] value Candidate evidence.
     * @return Evidence when frame, epoch, revision, and prefixes are valid.
     */
    static std::optional<GraphEvidence> DecodeEvidence(const GraphEvidence& value);

    /**
     * @brief Build graph evidence from an accepted map view.
     * @param[in] map Immutable map view.
     * @return Evidence carrying frame, epoch, revision, and observation cuts.
     */
    static GraphEvidence MakeGraphEvidence(const perception::MapReadView& map);

    /**
     * @brief True when evidence matches the map view that produced it.
     * @param[in] evidence Candidate evidence.
     * @param[in] map Map view to compare.
     * @return true when frame, epoch, revision, and observation cuts match.
     */
    static bool EvidenceMatchesMap(const GraphEvidence& evidence,
                                   const perception::MapReadView& map);
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_ROUTE_PROTOCOL_HPP_
