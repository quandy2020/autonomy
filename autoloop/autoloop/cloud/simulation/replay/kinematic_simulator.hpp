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
 * @file kinematic_simulator.hpp
 * @brief L5 deterministic closed-loop 2D unicycle simulator operating natively on
 *        automsgs Odometry, Twist, Point, and Detection2DArray.
 */

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "automsgs/msgs/geometry_msgs/point.pb.h"
#include "automsgs/msgs/geometry_msgs/twist.pb.h"
#include "automsgs/msgs/nav_msgs/odometry.pb.h"
#include "automsgs/msgs/vision_msgs/detection2d_array.pb.h"
#include "common/base/status.hpp"

namespace autoloop {
namespace cloud {

struct SimScenario {
    std::string scene_id;
    uint64_t seed{42};
    automsgs::msgs::nav_msgs::Odometry start{};
    automsgs::msgs::geometry_msgs::Point goal{};
    double goal_tolerance_m{0.25};
    double robot_radius_m{0.25};
    double dt_sec{0.1};
    int max_steps{200};
    int actuator_delay_steps{0};  ///< Models control-to-wheel pipeline latency.
    double max_vx{1.5};
    double max_wz{2.0};
    automsgs::msgs::vision_msgs::Detection2DArray obstacles{};
};

struct SimResult {
    bool reached_goal{false};
    bool collided{false};
    int steps_taken{0};
    double final_goal_dist_m{0.0};
    double min_obstacle_clearance_m{0.0};
    std::vector<automsgs::msgs::nav_msgs::Odometry> trajectory;
};

using SimPolicyFn = std::function<automsgs::msgs::geometry_msgs::Twist(
    const automsgs::msgs::nav_msgs::Odometry& state,
    const automsgs::msgs::geometry_msgs::Point& goal)>;

class KinematicSimulator {
public:
    /**
     * @brief Execute deterministic closed-loop rollout using canonical automsgs types.
     */
    static common::Status Run(const SimScenario& scenario,
                              const SimPolicyFn& policy, SimResult* result);
};

}  // namespace cloud
}  // namespace autoloop
