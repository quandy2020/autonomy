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
 * @file motion.hpp
 * @brief Shared differential-drive dynamics, control projection, and stage
 *        losses for rollout simulation and continuous refinement.
 */

#pragma once

#include "autonomy/planning/behavior/model/scene.hpp"

namespace autonomy::planning::behavior::detail {

/**
 * @class autonomy::planning::behavior::detail::MotionModel
 * @brief Integrate, clamp, and score single-step mobile base transitions.
 */
class MotionModel final
{
public:
    /**
     * @brief Project desired speed and heading increment onto longitudinal,
     *        angular-rate, angular-acceleration, and differential-drive wheel
     *        coupling bounds.
     * @param[in] s Current robot kinematic state.
     * @param[in] o Resolved motion and chassis limits.
     * @param[in,out] speed Target end-of-step linear speed (m/s).
     * @param[in,out] turn Target heading increment over @c o.dt() (rad).
     */
    static void ClampControl(const State& s, const Options& o, double& speed,
                             double& turn);

    /**
     * @brief Advance one interval using midpoint unicycle integration.
     * @param[in] s Current robot kinematic state.
     * @param[in] speed Bounded end-of-step linear speed (m/s).
     * @param[in] turn Bounded heading increment (rad).
     * @param[in] o Resolved motion limits.
     * @param[out] out Integrated next robot state.
     */
    static void Integrate(const State& s, double speed, double turn,
                          const Options& o, State& out);

    /**
     * @brief Accumulate steering, acceleration, and goal-tracking effort.
     * @param[in] a Start-of-step robot state.
     * @param[in] b End-of-step robot state.
     * @param[in] goal Local navigation target (m).
     * @param[in] o Resolved planning options.
     * @return Non-negative stage motion cost.
     */
    static double MotionLoss(const State& a, const State& b, const Point& goal,
                             const Options& o);

    /**
     * @brief Score dynamic obstacle proximity and optional reciprocal yielding.
     * @param[in] a Start-of-step robot state.
     * @param[in] b End-of-step robot state.
     * @param[in] scene Dynamic obstacle scenario.
     * @param[in] step Zero-based discrete step index.
     * @param[in] o Resolved planning options.
     * @param[in,out] progress Optional reactive time-progress vector updated
     *                         when @c model_yielding is enabled.
     * @return Non-negative proximity penalty, or +inf on swept contact.
     */
    static double ProximityLoss(const State& a, const State& b,
                                const Scenario& scene, int step,
                                const Options& o, AgentProgress* progress);

private:
    MotionModel() = delete;
};

}  // namespace autonomy::planning::behavior::detail
