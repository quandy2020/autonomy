/*
 * Copyright 2026 Autodriver contributors duyongquan (quandy2020@126.com)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#pragma once

/**
 * @file steering_path.hpp
 * @brief Convert steering samples to executable turn segments.
 *
 * Ported from Fields2Cover (BSD-3, Wageningen University).
 */

#include <cmath>
#include <vector>

#include "autonomy/common/math/steering/types.hpp"
#include "autonomy/planning/planner/fields2cover/types.hpp"

namespace autonomy::planning::planner::fields2cover::pp {

namespace steer = autonomy::common::math::steering;

/**
 * @brief Convert steering-library states into a Fields2Cover path.
 * @param[in] samples Ordered poses with signed driving directions.
 * @param[in] speed Turn speed in meters per second.
 * @return One state per sample, including a zero-length terminal pose.
 */
inline types::Path SteerStatesToPath(const std::vector<steer::State>& samples,
                                     double speed) {
    types::Path path;
    path.GetStates().reserve(samples.size());
    for (std::size_t index = 0; index < samples.size(); ++index) {
        const auto& sample = samples[index];
        double length = 0.0;
        if (index + 1 < samples.size()) {
            const auto& next = samples[index + 1];
            length = std::hypot(next.x - sample.x, next.y - sample.y);
        }
        path.AddState(F2CPoint(sample.x, sample.y), sample.theta, length,
                      static_cast<types::PathDirection>(sample.d),
                      types::PathSectionType::TURN, speed);
    }
    return path;
}

}  // namespace autonomy::planning::planner::fields2cover::pp
