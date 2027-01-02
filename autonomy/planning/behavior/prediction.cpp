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

/**
 * @file prediction.cpp
 * @brief Populate geometry and agent messages for planar predictions (implementation).
 */
#include "autonomy/planning/behavior/prediction.hpp"

#include <cmath>
#include <unordered_map>
#include <vector>

namespace autonomy::planning::behavior {

Point Prediction::MakePoint(double x, double y) {
    Point point;
    point.set_x(x);
    point.set_y(y);
    return point;
}

Obstacle Prediction::MakeObstacle(double x, double y, double vx, double vy,
                                  float radius) {
    Obstacle agent;
    *agent.mutable_position()->mutable_position() = MakePoint(x, y);
    auto* velocity = agent.mutable_velocity()->mutable_linear();
    velocity->set_x(vx);
    velocity->set_y(vy);
    agent.set_radius(radius);
    return agent;
}

std::size_t Prediction::FillFromHuNavAgents(
    const automsgs::msgs::nav_msgs::Agents& agents, Request& request,
    double lateral_spread) {
    const auto& stamp = agents.header().stamp();
    const double seconds = stamp.sec() + stamp.nanosec() * 1e-9;
    if (seconds > 0.0 && std::isfinite(seconds))
        request.observation_time = seconds;

    // Group agents sharing the same positive id so pre-expanded multi-modal
    // predictions (e.g., from /prediction/agents) stay grouped with their
    // mode probabilities intact.
    std::vector<std::vector<const Obstacle*>> groups;
    std::unordered_map<int, std::size_t> id_to_group;
    for (const auto& agent : agents.agents()) {
        if (!agent.has_position() || !agent.position().has_position())
            continue;
        const int id = agent.id();
        if (id > 0) {
            auto [it, inserted] = id_to_group.emplace(id, groups.size());
            if (inserted) {
                groups.emplace_back();
            }
            groups[it->second].push_back(&agent);
        } else {
            groups.push_back({&agent});
        }
    }

    std::size_t added = 0;
    for (const auto& bucket : groups) {
        AgentModes group;
        if (bucket.size() > 1) {
            double weight_sum = 0.0;
            group.modes.reserve(bucket.size());
            group.weights.reserve(bucket.size());
            for (const Obstacle* mode : bucket) {
                group.modes.push_back(*mode);
                const double p = (std::isfinite(mode->probability()) &&
                                  mode->probability() > 0.0f)
                                     ? static_cast<double>(mode->probability())
                                     : 0.0;
                group.weights.push_back(p);
                weight_sum += p;
            }
            if (weight_sum > 1e-9) {
                for (double& w : group.weights) {
                    w /= weight_sum;
                }
            } else {
                const double uniform =
                    1.0 / static_cast<double>(group.weights.size());
                for (double& w : group.weights) {
                    w = uniform;
                }
            }
        } else {
            const Obstacle& agent = *bucket.front();
            const double vx = agent.velocity().linear().x();
            const double vy = agent.velocity().linear().y();
            const double speed = std::hypot(vx, vy);
            if (lateral_spread > 0.0 && speed > 0.05) {
                const double c = std::cos(lateral_spread);
                const double s = std::sin(lateral_spread);
                Obstacle left = agent;
                left.mutable_velocity()->mutable_linear()->set_x(c * vx -
                                                                 s * vy);
                left.mutable_velocity()->mutable_linear()->set_y(s * vx +
                                                                 c * vy);
                Obstacle right = agent;
                right.mutable_velocity()->mutable_linear()->set_x(c * vx +
                                                                  s * vy);
                right.mutable_velocity()->mutable_linear()->set_y(-s * vx +
                                                                  c * vy);
                group.modes = {agent, std::move(left), std::move(right)};
                group.weights = {0.6, 0.2, 0.2};
            } else {
                group.modes = {agent};
                group.weights = {1.0};
            }
        }
        request.predictions.push_back(std::move(group));
        ++added;
    }
    return added;
}

}  // namespace autonomy::planning::behavior
