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
 * @file decision_types.cpp
 * @brief Validate robot state and physical planning limits (implementation).
 */
#include "autonomy/planning/behavior/model/decision_types.hpp"

#include <cmath>
#include <initializer_list>

namespace autonomy::planning::behavior::detail {
bool InputValidator::ValidInput(const Request& r, const Options& o) {
    for (double value :
         {o.radius(), o.max_speed(), o.acceleration(), o.max_yaw_rate(), o.dt(),
          o.divergence(), o.observation_sigma(), o.improvement_tolerance()}) {
        if (!std::isfinite(value) || value <= 0)
            return false;
    }
    for (double offset : o.footprint_offsets()) {
        if (!std::isfinite(offset) || std::abs(offset) > 5.0)
            return false;
    }
    return std::isfinite(o.corridor_radius()) && o.corridor_radius() >= 0 &&
           std::isfinite(o.ssc_max_inflate()) && o.ssc_max_inflate() >= 0 &&
           std::isfinite(o.max_yaw_acceleration()) &&
           o.max_yaw_acceleration() >= 0 && std::isfinite(o.wheel_base()) &&
           o.wheel_base() >= 0 && std::isfinite(o.latency()) &&
           o.latency() >= 0 && o.latency() <= o.dt() * o.steps() && o.refinement_iterations() >= 0 &&
           o.refinement_iterations() <= 10 &&
           std::isfinite(r.robot.position.x()) &&
           std::isfinite(r.robot.position.y()) &&
           std::isfinite(r.local_goal.x()) &&
           std::isfinite(r.local_goal.y()) && std::isfinite(r.robot.yaw) &&
           std::isfinite(r.robot.yaw_rate) &&
           std::abs(r.robot.yaw_rate) <= o.max_yaw_rate() + 1e-9 &&
           r.robot.speed >= 0 && r.robot.speed <= o.max_speed() &&
           o.margin() >= 0 && std::isfinite(o.margin()) &&
           o.switch_cost() >= 0 && std::isfinite(o.switch_cost()) &&
           o.alpha() >= 0 && o.alpha() < 1 && o.steps() >= 2 &&
           o.steps() <= 200 && o.max_shared_steps() >= 1 &&
           o.max_shared_steps() < o.steps() &&
           o.max_speed() <= o.acceleration() * o.dt() * (o.steps() - 1) &&
           r.ongoing >= Action::kFollow && r.ongoing <= Action::kBrake;
}

}  // namespace autonomy::planning::behavior::detail
