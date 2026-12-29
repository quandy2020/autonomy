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
 * @brief L5 deterministic closed-loop 2D unicycle simulator.
 */

#include "cloud/simulation/replay/kinematic_simulator.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>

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

    SimState st = scenario.start;
    result->trajectory.push_back(st);

    std::deque<std::pair<double, double>> delay_pipe;
    for (int i = 0; i < scenario.actuator_delay_steps; ++i) {
        delay_pipe.emplace_back(0.0, 0.0);
    }

    for (int step = 0; step < scenario.max_steps; ++step) {
        const auto raw_cmd = policy(st, scenario.goal_x, scenario.goal_y);
        double req_vx = std::isfinite(raw_cmd.first) ? raw_cmd.first : 0.0;
        double req_wz = std::isfinite(raw_cmd.second) ? raw_cmd.second : 0.0;
        req_vx = std::clamp(req_vx, -scenario.max_vx, scenario.max_vx);
        req_wz = std::clamp(req_wz, -scenario.max_wz, scenario.max_wz);

        std::pair<double, double> applied{req_vx, req_wz};
        if (scenario.actuator_delay_steps > 0) {
            delay_pipe.push_back(applied);
            applied = delay_pipe.front();
            delay_pipe.pop_front();
        }

        // RK2 midpoint unicycle kinematic step.
        const double mid_yaw = st.yaw + 0.5 * applied.second * scenario.dt_sec;
        st.x += applied.first * std::cos(mid_yaw) * scenario.dt_sec;
        st.y += applied.first * std::sin(mid_yaw) * scenario.dt_sec;
        st.yaw = WrapAngle(st.yaw + applied.second * scenario.dt_sec);
        st.vx = applied.first;
        st.wz = applied.second;
        result->trajectory.push_back(st);
        result->steps_taken = step + 1;

        for (const auto& obs : scenario.obstacles) {
            const double clearance = std::hypot(st.x - obs.x, st.y - obs.y) -
                                     (obs.radius_m + scenario.robot_radius_m);
            if (clearance < result->min_obstacle_clearance_m) {
                result->min_obstacle_clearance_m = clearance;
            }
            if (clearance <= 0.0) {
                result->collided = true;
                result->final_goal_dist_m =
                    std::hypot(scenario.goal_x - st.x, scenario.goal_y - st.y);
                return common::Status::OK();
            }
        }

        const double gdist =
            std::hypot(scenario.goal_x - st.x, scenario.goal_y - st.y);
        if (gdist <= scenario.goal_tolerance_m) {
            result->reached_goal = true;
            result->final_goal_dist_m = gdist;
            return common::Status::OK();
        }
    }

    result->final_goal_dist_m =
        std::hypot(scenario.goal_x - st.x, scenario.goal_y - st.y);
    return common::Status::OK();
}

}  // namespace cloud
}  // namespace autoloop
