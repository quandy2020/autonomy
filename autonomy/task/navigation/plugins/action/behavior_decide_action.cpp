/*
 * Copyright 2026 The Openbot Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @file behavior_decide_action.cpp
 * @brief BehaviorTree action node invoking EPSILON + MARC + SSC mobile behavior
 *        planning to produce local bypass/corridor paths and speed ceilings.
 */

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <string>

#include "autolink/node/node.hpp"
#include "automsgs/msgs/geometry_msgs/pose_stamped.pb.h"
#include "automsgs/msgs/geometry_msgs/twist_stamped.pb.h"
#include "automsgs/msgs/map_msgs/occupancy_grid.pb.h"
#include "automsgs/msgs/nav_msgs/agents.pb.h"
#include "automsgs/msgs/nav_msgs/odometry.pb.h"
#include "automsgs/msgs/nav_msgs/path.pb.h"
#include "autonomy/common/math/line_segment2d.hpp"
#include "autonomy/common/math/vec2d.hpp"
#include "autonomy/planning/behavior/model/grid.hpp"
#include "autonomy/planning/behavior/navigation.hpp"
#include "autonomy/planning/behavior/pomdp.hpp"
#include "autonomy/task/behavior_tree/plugins/bt_node_base.hpp"
#include "autonomy/task/navigation/navigation_client.hpp"
#include "autonomy/task/navigation/plugins/plugin_utils.hpp"

namespace autonomy::task::plugins::navigation {

namespace behavior = ::autonomy::planning::behavior;

/**
 * @class autonomy::task::plugins::navigation::BehaviorDecideAction
 * @brief Synchronous BT action node that runs PomdpPlanner on the active
 *        global path and dynamic agents, emitting a certified local reference
 *        path, speed ceiling, semantic action, and global-replan signal.
 */
class BehaviorDecideAction : public BT::SyncActionNode
{
public:
    BehaviorDecideAction(const std::string& name, const BT::NodeConfig& config)
        : BT::SyncActionNode(name, config) {}

    static BT::PortsList providedPorts()
    {
        return {
            BT::InputPort<automsgs::msgs::nav_msgs::Path>(
                "path", "Global reference path from ComputePathToPose"),
            BT::InputPort<automsgs::msgs::geometry_msgs::PoseStamped>(
                "robot_pose", "Current robot pose in the planning frame"),
            BT::InputPort<automsgs::msgs::geometry_msgs::TwistStamped>(
                "robot_velocity", "Current measured robot twist"),
            BT::InputPort<automsgs::msgs::nav_msgs::Agents>(
                "agents", "Optional dynamic agents in the planning frame"),
            BT::InputPort<std::shared_ptr<
                const automsgs::msgs::map_msgs::OccupancyGrid>>(
                "map", "Optional immutable static OccupancyGrid snapshot"),
            BT::InputPort<std::string>(
                "agents_topic", "/prediction/agents",
                "Fallback Autolink topic for predicted nav_msgs::Agents"),
            BT::InputPort<std::string>(
                "odom_topic", "/odom",
                "Fallback Autolink topic for nav_msgs::Odometry"),
            BT::InputPort<std::string>(
                "map_topic", "/map",
                "Fallback Autolink topic for map_msgs::OccupancyGrid"),
            BT::InputPort<int>("samples_per_segment", 4,
                               "Sub-samples per C2 quintic Bezier segment"),
            BT::InputPort<double>("alpha", 0.8, "MARC CVaR confidence [0, 1)"),
            BT::InputPort<double>("corridor_radius", 0.02,
                                  "EPSILON SSC base corridor radius (m)"),
            BT::InputPort<double>("ssc_max_inflate", 0.15,
                                  "EPSILON anisotropic SSC max inflation (m)"),
            BT::InputPort<bool>("model_yielding", true,
                                "Enable multi-agent reciprocal yielding"),
            BT::InputPort<int>("replan_threshold", 5,
                               "Consecutive blocked ticks before replan"),
            BT::OutputPort<automsgs::msgs::nav_msgs::Path>(
                "behavior_path", "Certified local bypass/SSC reference path"),
            BT::OutputPort<int>("behavior_action",
                                "Selected Action (0=Follow..4=Brake)"),
            BT::OutputPort<double>("speed_limit",
                                   "First-step safe speed ceiling (m/s)"),
            BT::OutputPort<bool>("needs_replan",
                                 "True when persistent blockage needs replan"),
            BT::OutputPort<int>("error_code_id"),
            BT::OutputPort<std::string>("error_msg"),
        };
    }

    BT::NodeStatus tick() override
    {
        automsgs::msgs::nav_msgs::Path global_path;
        if (!getInput("path", global_path) || global_path.poses_size() == 0) {
            SetErrorPorts(*this, 1, "BehaviorDecide: empty global path");
            setOutput("needs_replan", true);
            return BT::NodeStatus::FAILURE;
        }

        EnsurePlanner();
        EnsureSubscriptions();

        behavior::Request req;
        automsgs::msgs::geometry_msgs::PoseStamped pose;
        automsgs::msgs::nav_msgs::Odometry cached_odom;
        bool has_cached_odom = false;
        {
            std::lock_guard<std::mutex> lock(cache_->mutex);
            if (cache_->has_odom) {
                cached_odom = cache_->odom;
                has_cached_odom = true;
            }
        }

        if (getInput("robot_pose", pose) && pose.pose().has_position()) {
            req.robot.position = pose.pose().position();
            const auto& q = pose.pose().orientation();
            req.robot.yaw = 2.0 * std::atan2(q.z(), q.w());
        } else if (has_cached_odom &&
                   cached_odom.pose().pose().pose().has_position()) {
            const auto& p = cached_odom.pose().pose().pose();
            req.robot.position = p.position();
            const auto& q = p.orientation();
            req.robot.yaw = 2.0 * std::atan2(q.z(), q.w());
        } else {
            req.robot.position = global_path.poses(0).pose().position();
            const auto& q = global_path.poses(0).pose().orientation();
            req.robot.yaw = 2.0 * std::atan2(q.z(), q.w());
        }

        automsgs::msgs::geometry_msgs::TwistStamped velocity;
        if (getInput("robot_velocity", velocity)) {
            if (velocity.twist().has_linear())
                req.robot.speed = std::clamp(velocity.twist().linear().x(), 0.0,
                                             options_.max_speed());
            if (velocity.twist().has_angular())
                req.robot.yaw_rate = std::clamp(velocity.twist().angular().z(),
                                                -options_.max_yaw_rate(),
                                                options_.max_yaw_rate());
        } else if (has_cached_odom) {
            const auto& tw = cached_odom.twist().twist();
            if (tw.has_linear())
                req.robot.speed = std::clamp(tw.linear().x(), 0.0,
                                             options_.max_speed());
            if (tw.has_angular())
                req.robot.yaw_rate = std::clamp(tw.angular().z(),
                                                -options_.max_yaw_rate(),
                                                options_.max_yaw_rate());
        }
        req.ongoing = ongoing_;

        automsgs::msgs::nav_msgs::Agents agents;
        bool has_agents = getInput("agents", agents) && agents.agents_size() > 0;
        if (!has_agents) {
            std::lock_guard<std::mutex> lock(cache_->mutex);
            if (cache_->has_agents && cache_->agents.agents_size() > 0) {
                agents = cache_->agents;
                has_agents = true;
            }
        }
        if (has_agents) {
            behavior::Prediction::FillFromHuNavAgents(agents, req);
        }

        // Compute local lookahead goal along the global path.
        if (!ComputeLookahead(global_path, req.robot.position,
                              options_.dt() * options_.steps() *
                                  options_.max_speed(),
                              req.local_goal)) {
            SetErrorPorts(*this, 2, "BehaviorDecide: invalid global path");
            return BT::NodeStatus::FAILURE;
        }

        behavior::MapCheck map_check;
        behavior::ClearanceCheck clearance_check;
        std::shared_ptr<const automsgs::msgs::map_msgs::OccupancyGrid> map_msg;
        if (!getInput("map", map_msg) || !map_msg) {
            std::lock_guard<std::mutex> lock(cache_->mutex);
            map_msg = cache_->map;
        }
        if (map_msg && grid_.Update(map_msg)) {
            map_check = [this](const behavior::Point& a,
                               const behavior::Point& b, double radius) {
                return grid_.Free(a, b, radius);
            };
            clearance_check = [this](const behavior::Point& p, double range,
                                     double& gx, double& gy) {
                Eigen::Vector2d grad;
                const double dist = grid_.Clearance(p, range, grad);
                gx = grad.x();
                gy = grad.y();
                return dist;
            };
        }

        const behavior::Decision decision =
            planner_->Plan(req, map_check, clearance_check);
        int replan_threshold = 5;
        getInput("replan_threshold", replan_threshold);

        if (decision.status != behavior::kSuccess ||
            decision.action == behavior::kBrake) {
            ++blocked_cycles_;
            const bool need_replan =
                replan_threshold >= 1 && blocked_cycles_ >= replan_threshold;
            setOutput("behavior_action", static_cast<int>(behavior::kBrake));
            setOutput("speed_limit", 0.0);
            setOutput("needs_replan", need_replan);
            setOutput("behavior_path", global_path);
            SetErrorPorts(*this, 3,
                          decision.status == behavior::kInfeasible
                              ? "BehaviorDecide: infeasible"
                              : "BehaviorDecide: emergency brake");
            return BT::NodeStatus::FAILURE;
        }

        blocked_cycles_ = 0;
        ongoing_ = decision.action;

        // Export highest-probability branch (resampling C2 quintic Bezier when
        // certified) via Navigation::ExportReferencePath.
        int samples_per_segment = 4;
        getInput("samples_per_segment", samples_per_segment);
        automsgs::msgs::nav_msgs::Path local_path;
        if (!behavior::Navigation::ExportReferencePath(
                decision, global_path.header().frame_id(), local_path,
                std::max(1, samples_per_segment))) {
            local_path = global_path;
        }

        ClearErrorPorts(*this);
        setOutput("behavior_path", local_path);
        setOutput("behavior_action", static_cast<int>(decision.action));
        setOutput("speed_limit", decision.branches[0].trajectory[1].speed);
        setOutput("needs_replan", false);
        return BT::NodeStatus::SUCCESS;
    }

private:
    void EnsurePlanner()
    {
        if (planner_)
            return;
        behavior::Options raw = behavior::DefaultOptions();
        double alpha = raw.alpha();
        double corridor_radius = raw.corridor_radius();
        double ssc_max_inflate = raw.ssc_max_inflate();
        bool model_yielding = raw.model_yielding();
        getInput("alpha", alpha);
        getInput("corridor_radius", corridor_radius);
        getInput("ssc_max_inflate", ssc_max_inflate);
        getInput("model_yielding", model_yielding);
        raw.set_alpha(alpha);
        raw.set_corridor_radius(corridor_radius);
        raw.set_ssc_max_inflate(ssc_max_inflate);
        raw.set_model_yielding(model_yielding);
        options_ = behavior::ResolveOptions(raw);
        planner_ = std::make_unique<behavior::PomdpPlanner>(options_);
    }

    static bool ComputeLookahead(const automsgs::msgs::nav_msgs::Path& path,
                                 const behavior::Point& robot, double lookahead,
                                 behavior::Point& goal)
    {
        using autonomy::common::math::LineSegment2d;
        using autonomy::common::math::Vec2d;
        if (path.poses_size() == 0)
            return false;
        double best = std::numeric_limits<double>::infinity();
        int index = 0;
        for (int i = 0; i < path.poses_size(); ++i) {
            const auto& end = path.poses(i).pose().position();
            const auto& start =
                path.poses(std::max(0, i - 1)).pose().position();
            const LineSegment2d seg(Vec2d(start.x(), start.y()),
                                    Vec2d(end.x(), end.y()));
            Vec2d nearest;
            const double d =
                seg.DistanceTo(Vec2d(robot.x(), robot.y()), &nearest);
            if (d < best) {
                best = d;
                index = i;
                goal.set_x(nearest.x());
                goal.set_y(nearest.y());
            }
        }
        if (!std::isfinite(best))
            return false;
        for (int i = index; i < path.poses_size(); ++i) {
            const auto& end = path.poses(i).pose().position();
            const double len =
                std::hypot(end.x() - goal.x(), end.y() - goal.y());
            if (len > lookahead) {
                const double t = lookahead / len;
                goal.set_x(goal.x() + t * (end.x() - goal.x()));
                goal.set_y(goal.y() + t * (end.y() - goal.y()));
                break;
            }
            lookahead -= len;
            goal = end;
        }
        return true;
    }

    void EnsureSubscriptions()
    {
        if (subscriptions_initialized_)
            return;
        subscriptions_initialized_ = true;
        auto client = autonomy::task::navigation::NavigationClient::FromNode(
            *this);
        if (!client || !client->node())
            return;
        auto node = client->node();
        const std::weak_ptr<TopicCache> weak_cache = cache_;

        std::string agents_topic = "/prediction/agents";
        std::string odom_topic = "/odom";
        std::string map_topic = "/map";
        getInput("agents_topic", agents_topic);
        getInput("odom_topic", odom_topic);
        getInput("map_topic", map_topic);

        if (!agents_topic.empty()) {
            agents_reader_ = node->CreateReader<automsgs::msgs::nav_msgs::Agents>(
                agents_topic,
                [weak_cache](
                    const std::shared_ptr<automsgs::msgs::nav_msgs::Agents>&
                        msg) {
                    if (!msg)
                        return;
                    if (auto c = weak_cache.lock()) {
                        std::lock_guard<std::mutex> lock(c->mutex);
                        c->agents = *msg;
                        c->has_agents = true;
                    }
                });
        }
        if (!odom_topic.empty()) {
            odom_reader_ = node->CreateReader<automsgs::msgs::nav_msgs::Odometry>(
                odom_topic,
                [weak_cache](
                    const std::shared_ptr<automsgs::msgs::nav_msgs::Odometry>&
                        msg) {
                    if (!msg)
                        return;
                    if (auto c = weak_cache.lock()) {
                        std::lock_guard<std::mutex> lock(c->mutex);
                        c->odom = *msg;
                        c->has_odom = true;
                    }
                });
        }
        if (!map_topic.empty()) {
            map_reader_ =
                node->CreateReader<automsgs::msgs::map_msgs::OccupancyGrid>(
                    map_topic,
                    [weak_cache](
                        const std::shared_ptr<
                            automsgs::msgs::map_msgs::OccupancyGrid>& msg) {
                        if (!msg)
                            return;
                        if (auto c = weak_cache.lock()) {
                            std::lock_guard<std::mutex> lock(c->mutex);
                            c->map = msg;
                        }
                    });
        }
    }

    struct TopicCache {
        std::mutex mutex;
        automsgs::msgs::nav_msgs::Agents agents;
        bool has_agents = false;
        automsgs::msgs::nav_msgs::Odometry odom;
        bool has_odom = false;
        std::shared_ptr<const automsgs::msgs::map_msgs::OccupancyGrid> map;
    };

    behavior::Options options_;
    std::unique_ptr<behavior::PomdpPlanner> planner_;
    behavior::detail::Grid grid_;
    behavior::Action ongoing_ = behavior::kFollow;
    int blocked_cycles_ = 0;
    bool subscriptions_initialized_ = false;
    std::shared_ptr<TopicCache> cache_ = std::make_shared<TopicCache>();
    std::shared_ptr<autolink::Reader<automsgs::msgs::nav_msgs::Agents>>
        agents_reader_;
    std::shared_ptr<autolink::Reader<automsgs::msgs::nav_msgs::Odometry>>
        odom_reader_;
    std::shared_ptr<autolink::Reader<automsgs::msgs::map_msgs::OccupancyGrid>>
        map_reader_;
};

}  // namespace autonomy::task::plugins::navigation

BT_REGISTER_NODES(factory)
{
    factory.registerNodeType<
        autonomy::task::plugins::navigation::BehaviorDecideAction>(
        "BehaviorDecide");
    factory.registerNodeType<
        autonomy::task::plugins::navigation::BehaviorDecideAction>(
        "PlanBehavior");
}
