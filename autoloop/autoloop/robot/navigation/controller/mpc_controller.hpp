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

#pragma once

/**
 * @file mpc_controller.hpp
 * @brief L0 receding-horizon unicycle MPC/DWA rollout controller operating natively on
 *        automsgs Pose2D, Point, and Twist.
 */

#include <vector>

#include "automsgs/msgs/geometry_msgs/point.pb.h"
#include "automsgs/msgs/geometry_msgs/pose2d.pb.h"
#include "automsgs/msgs/geometry_msgs/twist.pb.h"
#include "common/base/status.hpp"

namespace autoloop {
namespace robot {

struct MpcConfig {
    int horizon_steps{10};
    double dt_sec{0.1};
    double max_vx{1.2};
    double max_wz{1.8};
    double obstacle_clearance_m{0.35};
};

class MpcController {
public:
    common::Status Init();
    common::Status Init(const MpcConfig& cfg);

    /**
     * @brief Evaluate candidate rollouts minimizing goal + obstacle + control cost.
     */
    common::Status ComputeCommand(
        const automsgs::msgs::geometry_msgs::Pose2D& pose,
        const automsgs::msgs::geometry_msgs::Point& goal,
        const std::vector<automsgs::msgs::geometry_msgs::Point>& obstacles,
        automsgs::msgs::geometry_msgs::Twist* cmd) const;

    bool ok() const { return ok_; }

private:
    MpcConfig cfg_{};
    bool ok_{false};
};

}  // namespace robot
}  // namespace autoloop
