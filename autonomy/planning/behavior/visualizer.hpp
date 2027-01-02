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
 * @file visualizer.hpp
 * @brief Convert behavior Decision trees, emergency fallbacks, and EPSILON SSC
 *        corridors into automsgs visualization_msgs::MarkerArray for autoviz.
 */

#pragma once

#include <string>

#include "automsgs/msgs/visualization_msgs/marker_array.pb.h"
#include "autonomy/planning/behavior/types.hpp"

namespace autonomy::planning::behavior {

/**
 * @class autonomy::planning::behavior::BehaviorVisualizer
 * @brief Stateless converter producing autoviz-compatible MarkerArray messages
 *        from a PomdpPlanner Decision.
 */
class BehaviorVisualizer final
{
public:
    using MarkerArray = automsgs::msgs::visualization_msgs::MarkerArray;

    /**
     * @brief Build a MarkerArray visualizing contingency branches, braking
     *        fallback, certified SSC cubes, and C2 quintic Bezier references.
     * @param[in] decision Behavior planner output to visualize.
     * @param[in] frame_id Planning coordinate frame name (e.g. "map").
     * @param[in] samples_per_segment Sub-samples per quintic segment (>= 1).
     * @return Populated MarkerArray (empty when @p decision is not kSuccess).
     */
    static MarkerArray ToMarkerArray(const Decision& decision,
                                     const std::string& frame_id,
                                     int samples_per_segment = 4);

private:
    BehaviorVisualizer() = delete;
};

}  // namespace autonomy::planning::behavior
