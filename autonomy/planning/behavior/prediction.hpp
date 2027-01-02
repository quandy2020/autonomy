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
 * @file prediction.hpp
 * @brief Construct planar automsgs observations from numerical predictions.
 */

#pragma once

#include "automsgs/msgs/nav_msgs/agents.pb.h"
#include "autonomy/planning/behavior/types.hpp"

namespace autonomy::planning::behavior {

/**
 * @class autonomy::planning::behavior::Prediction
 * @brief Static factory helpers for building planar automsgs inputs.
 */
class Prediction final
{
public:
    /**
     * @brief Build a planar position message in metres.
     * @param[in] x X coordinate in the planning frame (m).
     * @param[in] y Y coordinate in the planning frame (m).
     * @return Populated automsgs geometry_msgs::Point.
     */
    static Point MakePoint(double x, double y);

    /**
     * @brief Build a constant-velocity circular obstacle in the planning frame.
     * @param[in] x Initial X position (m).
     * @param[in] y Initial Y position (m).
     * @param[in] vx World-frame linear velocity along X (m/s).
     * @param[in] vy World-frame linear velocity along Y (m/s).
     * @param[in] radius Obstacle footprint radius (m).
     * @return Populated automsgs nav_msgs::Agent.
     */
    static Obstacle MakeObstacle(double x, double y, double vx, double vy,
                                 float radius);

    /**
     * @brief Populate @p request.predictions and @p request.observation_time
     *        from a live automsgs nav_msgs::Agents stream.
     *
     * Moving agents with positive @p lateral_spread expand into three intent
     * modes (nominal velocity weight 0.6, +/- @p lateral_spread rad rotated
     * velocity weight 0.2 each) preserving Agent::id for cross-cycle
     * BeliefFilter tracking. Stationary agents remain single-mode.
     * @param[in] agents Synchronized HuNav agent list in the planning frame.
     * @param[in,out] request Planning request populated with predictions and
     *                        timestamp.
     * @param[in] lateral_spread Half-angle (rad) for left/right intent modes
     *                           (0 disables angular splitting).
     * @return Number of agents added to @p request.predictions.
     */
    static std::size_t FillFromHuNavAgents(
        const automsgs::msgs::nav_msgs::Agents& agents, Request& request,
        double lateral_spread = 0.35);

private:
    Prediction() = delete;
};

}  // namespace autonomy::planning::behavior
