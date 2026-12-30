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
 * @file route_encoder.cpp
 * @brief Encode a FAR node path into the native PlannerServer route.
 */

#include "autonomy/planning/planner/far_planner/planning/route_encoder.hpp"

#include "autonomy/common/math/vec2d.hpp"
#include "autonomy/planning/planner/far_planner/route_protocol.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
namespace {

constexpr double kDuplicatePoseDistance = 1e-4;
constexpr double kGoalAdjustDistance = 1e-3;

}  // namespace

FarRoute RouteEncoder::Encode(const autonomy::navigation::Pose2d& start,
                              const autonomy::navigation::Pose2d& goal,
                              const PlanOutput& plan, const std::string& frame_id) {
    FarRoute result;
    result.path.mutable_header()->set_frame_id(frame_id);
    result.goal_pose = RouteProtocol::RoutePose(goal, frame_id);
    result.attempted = plan.planning_fails;
    if (plan.path.size() < 2) return result;

    RouteProtocol::AppendPathPose(&result.path, start, frame_id);
    for (const auto& node : plan.path) {
        if (!node) continue;
        const autonomy::navigation::Pose2d pose{node->position.x(), node->position.y(), 0.0};
        if (result.path.poses_size() > 0 &&
            autonomy::navigation::Distance(
                RouteProtocol::PathPose(result.path, result.path.poses_size() - 1), pose) <
                kDuplicatePoseDistance) {
            continue;
        }
        RouteProtocol::AppendPathPose(&result.path, pose, frame_id);
    }

    autonomy::navigation::Pose2d actual_goal = goal;
    if (plan.goal_node) {
        actual_goal = {plan.goal_node->position.x(), plan.goal_node->position.y(), goal.yaw};
    } else if (plan.free_goal.Norm() > 0.f) {
        actual_goal = {plan.free_goal.x(), plan.free_goal.y(), goal.yaw};
    }
    if (autonomy::navigation::Distance(
            RouteProtocol::PathPose(result.path, result.path.poses_size() - 1), actual_goal) >
        kGoalAdjustDistance) {
        RouteProtocol::AppendPathPose(&result.path, actual_goal, frame_id);
    }
    result.goal_pose = RouteProtocol::RoutePose(actual_goal, frame_id);
    result.goal_adjust_distance = autonomy::navigation::Distance(actual_goal, goal);
    result.goal_adjusted = result.goal_adjust_distance > kGoalAdjustDistance;

    for (int i = 1; i < result.path.poses_size(); ++i) {
        const auto previous = RouteProtocol::PathPose(result.path, i - 1);
        auto current = RouteProtocol::PathPose(result.path, i);
        result.length += autonomy::navigation::Distance(previous, current);
        current.yaw = autonomy::common::math::Vec2d(current.x - previous.x,
                                                    current.y - previous.y)
                          .Angle();
        *result.path.mutable_poses(i) = RouteProtocol::RoutePose(current, frame_id);
    }
    const auto last = RouteProtocol::PathPose(result.path, result.path.poses_size() - 1);
    *result.path.mutable_poses(result.path.poses_size() - 1) =
        RouteProtocol::RoutePose({last.x, last.y, goal.yaw}, frame_id);

    result.success = result.path.poses_size() >= 2 ||
                     (plan.reach_goal && result.path.poses_size() >= 1);
    result.attempted = plan.planning_fails;
    result.attempted_distance = autonomy::navigation::Distance(last, goal);
    result.used_momentum = plan.used_momentum;
    result.reach_goal = plan.reach_goal;
    return result;
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
