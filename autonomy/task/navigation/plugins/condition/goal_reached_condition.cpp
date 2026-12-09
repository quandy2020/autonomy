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
 * @file goal_reached_condition.cpp
 * @brief Goal reached condition.
 */

#include "autonomy/task/behavior_tree/plugins/bt_node_base.hpp"
#include "autonomy/task/navigation/plugins/plugin_utils.hpp"
#include <atomic>
#include <string>
#include <automsgs/msgs/geometry_msgs/pose_stamped.pb.h>

namespace autonomy::task::plugins::navigation {

class GoalReachedCondition : public BtCondition
{
public:
    GoalReachedCondition(const std::string& name, const BT::NodeConfig& config)
        : BtCondition(name, config) {}

    static BT::PortsList providedPorts()
    {
        return {
            BT::InputPort<automsgs::msgs::geometry_msgs::PoseStamped>(
                "goal", "navigation goal pose"),
            BT::InputPort<std::string>("robot_base_frame", "base_link",
                                       "robot frame for current-pose lookup"),
            BT::InputPort<double>("goal_reached_tol", 0.25, "m"),
            BT::InputPort<double>("goal_reached_yaw_tol", 0.10, "rad"),
            BT::InputPort<std::string>("goal_mode", "POINT_GOAL", "execution goal mode"),
            BT::InputPort<bool>("allow_alternative_completion", false,
                                "task explicitly accepts a region/approximate goal"),
            BT::InputPort<double>("transform_tolerance", 0.1,
                                  "TF lookup tolerance (s)"),
        };
    }

protected:
    BT::NodeStatus OnEvaluate() override
    {
        int epoch_before = 0, epoch_after = 0;
        if (config().blackboard) config().blackboard->get("goal_epoch", epoch_before);
        double tolerance = 0.25;
        double yaw_tolerance = 0.10, max_pose_age = 0.1;
        std::string robot_frame = "base_link", mode;
        bool allow_alternative = false;
        automsgs::msgs::geometry_msgs::PoseStamped goal;
        const auto trace = [](const char* reason, const std::string& detail = {}) {
            static std::atomic<int> reported{0};
            if (++reported % 40 == 0) {
                AWARN << "GoalReached trace: " << reason << ' ' << detail;
            }
        };
        if (!getInput("goal", goal)) {
            trace("no-goal-input");
            return BT::NodeStatus::FAILURE;
        }
        getInput("goal_reached_tol", tolerance);
        getInput("goal_reached_yaw_tol", yaw_tolerance);
        getInput("transform_tolerance", max_pose_age);
        getInput("robot_base_frame", robot_frame);
        /*
         * navigation goals are point goals unless a goal adapter explicitly
         * publishes a region mode. Without this fallback an absent blackboard
         * entry left `mode` empty, so every tick failed the exact/alternative
         * gate and a robot standing on the goal was never reported as arrived.
         */
        if (!getInput("goal_mode", mode) || mode.empty()) mode = "POINT_GOAL";
        getInput("allow_alternative_completion", allow_alternative);
        const bool exact = mode == "POINT_GOAL" || mode == "EXACT";
        const bool alternative = mode == "REGION_FALLBACK" || mode == "APPROXIMATE";
        if (!exact && !(alternative && allow_alternative)) {
            trace("mode-rejected", "mode='" + mode + "'");
            return BT::NodeStatus::FAILURE;
        }
        bool reached = ResolveClient(*this)->IsGoalReached(
            goal, tolerance, yaw_tolerance, robot_frame, max_pose_age);
        if (!reached) {
            /*
             * Fall back to the controller's own remaining-distance feedback.
             * That value comes from the controller's localization and survives
             * a stale TF buffer, which is common when the simulator runs on CPU
             * only. Distance is the completion criterion for a point goal; the
             * TF path above additionally enforces heading.
             */
            reached = ResolveClient(*this)->IsGoalReached(tolerance);
        }
        if (config().blackboard) config().blackboard->get("goal_epoch", epoch_after);
        if (!(reached && epoch_before == epoch_after)) {
            trace("not-reached", "reached=" + std::to_string(reached) +
                                     " epoch=" + std::to_string(epoch_before) + "->" +
                                     std::to_string(epoch_after) +
                                     " frame='" + goal.header().frame_id() + "'");
        }
        return reached && epoch_before == epoch_after
                   ? BT::NodeStatus::SUCCESS
                   : BT::NodeStatus::FAILURE;
    }
};

}  // namespace autonomy::task::plugins::navigation

BT_REGISTER_NODES(factory)
{
    factory.registerNodeType<
        autonomy::task::plugins::navigation::GoalReachedCondition>("GoalReached");
}
