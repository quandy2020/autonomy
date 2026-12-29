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
 * @file pure_pursuit_controller.cpp
 * @brief L0 Pure Pursuit geometric path-tracking controller.
 */

#include "robot/navigation/controller/pure_pursuit_controller.hpp"

#include <algorithm>
#include <cmath>

namespace autoloop {
namespace robot {

common::Status PurePursuitController::Init() {
    return Init(PurePursuitConfig{});
}

common::Status PurePursuitController::Init(const PurePursuitConfig& cfg) {
    if (cfg.lookahead_m <= 0.0 || cfg.target_speed_mps <= 0.0 ||
        cfg.max_angular_rps <= 0.0 || cfg.goal_tolerance_m <= 0.0) {
        return common::Status::Error("invalid pure pursuit config");
    }
    cfg_ = cfg;
    ok_ = true;
    return common::Status::OK();
}

common::Status PurePursuitController::ComputeCommand(
    const ControlPose2D& pose,
    const std::vector<std::pair<double, double>>& path_xy,
    ControlCmd* cmd) const {
    if (!ok_) {
        return common::Status::Error("pure pursuit not initialized");
    }
    if (cmd == nullptr || path_xy.empty()) {
        return common::Status::Error("empty path or null cmd");
    }
    const auto& goal = path_xy.back();
    const double goal_dist = std::hypot(goal.first - pose.x, goal.second - pose.y);
    if (goal_dist <= cfg_.goal_tolerance_m) {
        *cmd = ControlCmd{0.0, 0.0};
        return common::Status::OK();
    }

    // Select first waypoint at least lookahead_m ahead, or fall back to goal.
    std::pair<double, double> target = goal;
    for (const auto& wp : path_xy) {
        if (std::hypot(wp.first - pose.x, wp.second - pose.y) >=
            cfg_.lookahead_m) {
            target = wp;
            break;
        }
    }

    const double dx = target.first - pose.x;
    const double dy = target.second - pose.y;
    const double c = std::cos(-pose.yaw);
    const double s = std::sin(-pose.yaw);
    const double local_x = c * dx - s * dy;
    const double local_y = s * dx + c * dy;
    const double ld_sq = std::max(1e-4, local_x * local_x + local_y * local_y);
    const double curvature = 2.0 * local_y / ld_sq;

    // Reduce forward speed on tight turns and when approaching the goal.
    double vx = cfg_.target_speed_mps / (1.0 + 0.5 * std::abs(curvature));
    if (goal_dist < cfg_.lookahead_m) {
        vx *= std::max(0.25, goal_dist / cfg_.lookahead_m);
    }
    if (local_x < 0.0) {
        vx = 0.0;  // Rotate in place toward target behind robot.
    }
    double wz = (vx > 0.0) ? (vx * curvature)
                           : (local_y >= 0.0 ? cfg_.max_angular_rps * 0.5
                                             : -cfg_.max_angular_rps * 0.5);
    wz = std::clamp(wz, -cfg_.max_angular_rps, cfg_.max_angular_rps);
    *cmd = ControlCmd{vx, wz};
    return common::Status::OK();
}

}  // namespace robot
}  // namespace autoloop
