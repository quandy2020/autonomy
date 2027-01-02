/*
 * Copyright 2025 The Openbot Authors (duyongquan)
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

/** @file behavior_limit_test.cpp
 * @brief Exercise the real FollowPath command path with in-memory transport.
 */
#include <cmath>
#include <stdexcept>
#include "autonomy/control/checker/simple_goal_checker.hpp"
#include "autonomy/control/checker/simple_progress_checker.hpp"
#include "autonomy/control/controller_server.hpp"
#include "autonomy/planning/behavior/navigation.hpp"

namespace {
namespace c = autonomy::control;
namespace b = autonomy::planning::behavior;
using Nav = b::Navigation;

/// @brief Propose a known turn without using a hardware plugin.
class Turn final : public c::common::ControllerInterface
{
public:
    uint32_t ComputeVelocityCommands(const Nav::Pose&, const Nav::Velocity&,
                                     Nav::Velocity& command,
                                     c::common::GoalChecker*,
                                     std::string&) override {
        command.mutable_twist()->mutable_linear()->set_x(.6);
        command.mutable_twist()->mutable_angular()->set_z(.3);
        return c::proto::CONTROLLER_RESULT_SUCCESS;
    }
    bool IsGoalReached(double, double) override {
        return false;
    }
    void SetPlan(const Nav::Path& plan) override {
        last_plan_size = plan.poses_size();
    }
    void SetSpeedLimit(const double&, const bool&) override {}
    int last_plan_size = 0;
};

/// @brief Expose one native cycle without starting the action transport.
class TestServer final : public c::ControllerServer
{
public:
    explicit TestServer(c::NativeControllerIO io)
        : ControllerServer({}, Map(), std::move(io)) {
        current_controller_ = current_goal_checker_ =
            current_progress_checker_ = "test";
        controllers_["test"] = std::make_shared<Turn>();
        goal_checkers_["test"] =
            std::make_shared<c::checker::SimpleGoalChecker>();
        progress_checkers_["test"] =
            std::make_shared<c::checker::SimpleProgressChecker>();
        follow_path_active_ = true;
        current_path_.mutable_header()->set_frame_id("map");
        *current_path_.add_poses()->mutable_pose()->mutable_position() =
            b::Prediction::MakePoint(5, 2);
    }
    void Tick(const c::FollowPathLimits& limits = {}) {
        ComputeAndPublishVelocity(limits, .1);
    }
    static automsgs::msgs::nav_msgs::Odometry Feedback() {
        automsgs::msgs::nav_msgs::Odometry state;
        *state.mutable_header()->mutable_stamp() =
            automsgs::msgs::builtin_interfaces::TimeNow();
        state.mutable_header()->set_frame_id("map");
        state.set_child_frame_id("base_link");
        auto* pose = state.mutable_pose()->mutable_pose();
        *pose->mutable_header() = state.header();
        *pose->mutable_pose()->mutable_position() =
            b::Prediction::MakePoint(2, 2);
        pose->mutable_pose()->mutable_orientation()->set_w(1);
        state.mutable_twist()->mutable_twist()->mutable_linear()->set_x(.1);
        return state;
    }

private:
    static std::shared_ptr<autonomy::map::costmap_2d::Costmap2DWrapper> Map() {
        autonomy::map::proto::Costmap2DOptions options;
        options.set_enabled(false);
        options.set_frame_id("map");
        options.set_resolution(.1);
        options.set_width(8);
        options.set_height(8);
        options.add_plugins("none");
        return std::make_shared<autonomy::map::costmap_2d::Costmap2DWrapper>(
            options, "behavior_map");
    }
};
}  // namespace

int main(int, char** argv) {
    if (!autolink::Init(argv[0]))
        return 2;
    {
        auto grid = std::make_shared<Nav::Map>();
        grid->mutable_header()->set_frame_id("map");
        auto* m = grid->mutable_info();
        m->set_width(80);
        m->set_height(80);
        m->set_resolution(.1);
        m->mutable_origin()->mutable_orientation()->set_w(1);
        for (int i = 0; i < 6400; ++i)
            grid->add_data(0);
        Nav navigation({}, [&](const auto&, auto&) { return grid; });
        Nav::Velocity sent;
        int writes = 0;
        c::NativeControllerIO io;
        io.read_odometry = TestServer::Feedback;
        io.publish_command = [&](const auto& cmd) {
            sent = cmd;
            ++writes;
            return true;
        };
        TestServer server(io);
        server.SetBehaviorLimit(
            [&](const auto& path, const auto& pose, const auto& velocity) {
                return navigation.SpeedLimit(path, pose, velocity);
            });
        server.SetBehaviorPath([&](Nav::Path& out) {
            return navigation.ReferencePath(out);
        });
        server.Tick();
        if (writes != 1 || std::abs(sent.twist().linear().x() - .18) > 1e-8 ||
            std::abs(sent.twist().angular().z() - .09) > 1e-8)
            throw std::runtime_error("behavior cap must preserve curvature");
        c::FollowPathLimits limits;
        limits.linear_speed = .05;
        server.Tick(limits);
        if (writes != 2 || std::abs(sent.twist().linear().x() - .05) > 1e-8)
            throw std::runtime_error("goal cap must remain binding");
        grid.reset();
        server.Tick();
        if (writes != 3 || sent.twist().linear().x() != 0 ||
            sent.twist().angular().z() != 0)
            throw std::runtime_error("missing snapshot must stop both axes");
    }
    autolink::Clear();
}
