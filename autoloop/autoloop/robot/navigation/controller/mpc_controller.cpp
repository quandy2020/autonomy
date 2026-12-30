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
 * @file mpc_controller.cpp
 * @brief L0 receding-horizon kinematic MPC rollout controller (automsgs native).
 */

#include "robot/navigation/controller/mpc_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "common/base/automsgs_util.hpp"

namespace autoloop {
namespace robot {

common::Status MpcController::Init() { return Init(MpcConfig{}); }

common::Status MpcController::Init(const MpcConfig& cfg) {
    if (cfg.horizon_steps <= 0 || cfg.dt_sec <= 0.0 || cfg.max_vx <= 0.0 ||
        cfg.max_wz <= 0.0 || cfg.obstacle_clearance_m <= 0.0) {
        return common::Status::Error("invalid mpc config");
    }
    cfg_ = cfg;
    ok_ = true;
    return common::Status::OK();
}

common::Status MpcController::ComputeCommand(
    const automsgs::msgs::geometry_msgs::Pose2D& pose,
    const automsgs::msgs::geometry_msgs::Point& goal,
    const std::vector<automsgs::msgs::geometry_msgs::Point>& obstacles,
    automsgs::msgs::geometry_msgs::Twist* cmd) const {
    if (!ok_) {
        return common::Status::Error("mpc controller not initialized");
    }
    if (cmd == nullptr) {
        return common::Status::Error("null cmd");
    }
    const double init_dist =
        std::hypot(goal.x() - pose.x(), goal.y() - pose.y());
    if (init_dist <= 0.15) {
        *cmd = common::MakeTwist(0.0, 0.0);
        return common::Status::OK();
    }

    double best_cost = std::numeric_limits<double>::infinity();
    double best_vx = 0.0;
    double best_wz = 0.0;
    constexpr int kVxSamples = 5;
    constexpr int kWzSamples = 9;

    for (int iv = 0; iv < kVxSamples; ++iv) {
        const double vx =
            cfg_.max_vx * static_cast<double>(iv) / (kVxSamples - 1);
        for (int iw = 0; iw < kWzSamples; ++iw) {
            const double wz =
                -cfg_.max_wz +
                2.0 * cfg_.max_wz * static_cast<double>(iw) / (kWzSamples - 1);

            double x = pose.x();
            double y = pose.y();
            double yaw = pose.theta();
            bool collided = false;
            double min_obs_d = std::numeric_limits<double>::infinity();

            for (int step = 0; step < cfg_.horizon_steps; ++step) {
                x += vx * std::cos(yaw) * cfg_.dt_sec;
                y += vx * std::sin(yaw) * cfg_.dt_sec;
                yaw += wz * cfg_.dt_sec;
                for (const auto& obs : obstacles) {
                    const double d = std::hypot(x - obs.x(), y - obs.y());
                    if (d < min_obs_d) min_obs_d = d;
                    if (d < cfg_.obstacle_clearance_m) {
                        collided = true;
                        break;
                    }
                }
                if (collided) break;
            }
            if (collided) continue;

            const double goal_d = std::hypot(goal.x() - x, goal.y() - y);
            const double goal_ang = std::atan2(goal.y() - y, goal.x() - x);
            double heading_err = goal_ang - yaw;
            while (heading_err > 3.14159265358979323846)
                heading_err -= 6.28318530717958647692;
            while (heading_err < -3.14159265358979323846)
                heading_err += 6.28318530717958647692;

            const double obs_cost =
                std::isfinite(min_obs_d) ? (0.5 / std::max(0.1, min_obs_d)) : 0.0;
            const double cost = 2.0 * goal_d + 0.4 * std::abs(heading_err) +
                                obs_cost + 0.05 * std::abs(wz);
            if (cost < best_cost) {
                best_cost = cost;
                best_vx = vx;
                best_wz = wz;
            }
        }
    }
    *cmd = common::MakeTwist(best_vx, best_wz);
    return common::Status::OK();
}

}  // namespace robot
}  // namespace autoloop
