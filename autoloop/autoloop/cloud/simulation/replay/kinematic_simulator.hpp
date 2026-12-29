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
 * @brief L5 deterministic closed-loop 2D unicycle simulator with obstacle collision & actuator delay.
 */

#include <cstdint>
#include <functional>
#include <string>
#include <utility>
#include <vector>

#include "common/base/status.hpp"

namespace autoloop {
namespace cloud {

struct SimObstacle {
    double x{0.0};
    double y{0.0};
    double radius_m{0.3};
};

struct SimState {
    double x{0.0};
    double y{0.0};
    double yaw{0.0};
    double vx{0.0};
    double wz{0.0};
};

struct SimScenario {
    std::string scene_id;
    uint64_t seed{42};
    SimState start{};
    double goal_x{2.0};
    double goal_y{0.0};
    double goal_tolerance_m{0.25};
    double robot_radius_m{0.25};
    double dt_sec{0.1};
    int max_steps{200};
    int actuator_delay_steps{0};  ///< Models control-to-wheel pipeline latency.
    double max_vx{1.5};
    double max_wz{2.0};
    std::vector<SimObstacle> obstacles;
};

struct SimResult {
    bool reached_goal{false};
    bool collided{false};
    int steps_taken{0};
    double final_goal_dist_m{0.0};
    double min_obstacle_clearance_m{0.0};
    std::vector<SimState> trajectory;
};

using SimPolicyFn = std::function<std::pair<double, double>(
    const SimState& state, double goal_x, double goal_y)>;

class KinematicSimulator {
public:
    /**
     * @brief Execute deterministic closed-loop rollout for scenario using policy callback.
     */
    static common::Status Run(const SimScenario& scenario,
                              const SimPolicyFn& policy, SimResult* result);
};

}  // namespace cloud
}  // namespace autoloop
