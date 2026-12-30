/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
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
 * @file kinematic_simulator.cpp
 * @brief L5 deterministic closed-loop 2D unicycle simulator (automsgs native).
 */

#include "cloud/simulation/replay/kinematic_simulator.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <utility>

#include "common/base/automsgs_util.hpp"

namespace autoloop {
namespace cloud {
namespace {

constexpr double kPi = 3.14159265358979323846;

double WrapAngle(double a) {
    while (a > kPi) a -= 2.0 * kPi;
    while (a < -kPi) a += 2.0 * kPi;
    return a;
}

}  // namespace

common::Status KinematicSimulator::Run(const SimScenario& scenario,
                                       const SimPolicyFn& policy,
                                       SimResult* result) {
    if (!policy || result == nullptr) {
        return common::Status::Error("null policy or result");
    }
    if (scenario.dt_sec <= 0.0 || scenario.max_steps <= 0 ||
        scenario.max_vx <= 0.0 || scenario.max_wz <= 0.0 ||
        scenario.actuator_delay_steps < 0) {
        return common::Status::Error("invalid simulation scenario");
    }

    *result = SimResult{};
    result->trajectory.reserve(static_cast<size_t>(scenario.max_steps) + 1U);
    result->min_obstacle_clearance_m = std::numeric_limits<double>::infinity();

    automsgs::msgs::nav_msgs::Odometry st = scenario.start;
    if (st.pose().pose().pose().orientation().w() == 0.0 &&
        st.pose().pose().pose().orientation().z() == 0.0) {
        common::SetYawQuaternion(st.mutable_pose()
                                     ->mutable_pose()
                                     ->mutable_pose()
                                     ->mutable_orientation(),
                                 0.0);
    }
    result->trajectory.push_back(st);

    std::deque<std::pair<double, double>> delay_pipe;
    for (int i = 0; i < scenario.actuator_delay_steps; ++i) {
        delay_pipe.emplace_back(0.0, 0.0);
    }

    const double gx = scenario.goal.x();
    const double gy = scenario.goal.y();

    for (int step = 0; step < scenario.max_steps; ++step) {
        const auto raw_cmd = policy(st, scenario.goal);
        double req_vx =
            std::isfinite(raw_cmd.linear().x()) ? raw_cmd.linear().x() : 0.0;
        double req_wz =
            std::isfinite(raw_cmd.angular().z()) ? raw_cmd.angular().z() : 0.0;
        req_vx = std::clamp(req_vx, -scenario.max_vx, scenario.max_vx);
        req_wz = std::clamp(req_wz, -scenario.max_wz, scenario.max_wz);

        std::pair<double, double> applied{req_vx, req_wz};
        if (scenario.actuator_delay_steps > 0) {
            delay_pipe.push_back(applied);
            applied = delay_pipe.front();
            delay_pipe.pop_front();
        }

        auto* pose = st.mutable_pose()->mutable_pose()->mutable_pose();
        double x = pose->position().x();
        double y = pose->position().y();
        double yaw = common::YawFromQuaternion(pose->orientation());

        const double mid_yaw = yaw + 0.5 * applied.second * scenario.dt_sec;
        x += applied.first * std::cos(mid_yaw) * scenario.dt_sec;
        y += applied.first * std::sin(mid_yaw) * scenario.dt_sec;
        yaw = WrapAngle(yaw + applied.second * scenario.dt_sec);

        pose->mutable_position()->set_x(x);
        pose->mutable_position()->set_y(y);
        common::SetYawQuaternion(pose->mutable_orientation(), yaw);
        st.mutable_twist()->mutable_twist()->mutable_linear()->set_x(
            applied.first);
        st.mutable_twist()->mutable_twist()->mutable_angular()->set_z(
            applied.second);
        common::SetHeaderStampNs(
            st.mutable_header(),
            static_cast<int64_t>((step + 1) * scenario.dt_sec * 1e9), "odom");
        result->trajectory.push_back(st);
        result->steps_taken = step + 1;

        for (int i = 0; i < scenario.obstacles.detections_size(); ++i) {
            const auto& bb = scenario.obstacles.detections(i).bbox();
            const double ox = bb.center().position().x();
            const double oy = bb.center().position().y();
            const double radius = 0.5 * std::max(bb.size_x(), bb.size_y());
            const double clearance =
                std::hypot(x - ox, y - oy) - (radius + scenario.robot_radius_m);
            if (clearance < result->min_obstacle_clearance_m) {
                result->min_obstacle_clearance_m = clearance;
            }
            if (clearance <= 0.0) {
                result->collided = true;
                result->final_goal_dist_m = std::hypot(gx - x, gy - y);
                return common::Status::OK();
            }
        }

        const double gdist = std::hypot(gx - x, gy - y);
        if (gdist <= scenario.goal_tolerance_m) {
            result->reached_goal = true;
            result->final_goal_dist_m = gdist;
            return common::Status::OK();
        }
    }

    const auto& fp = st.pose().pose().pose().position();
    result->final_goal_dist_m = std::hypot(gx - fp.x(), gy - fp.y());
    return common::Status::OK();
}

}  // namespace cloud
}  // namespace autoloop
