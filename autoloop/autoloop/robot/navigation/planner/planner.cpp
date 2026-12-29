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
 * @file planner.cpp
 * @brief L0 planner combining A* global search with collision-checked moving-average smoothing.
 */

#include "robot/navigation/planner/planner.hpp"

namespace autoloop {
namespace robot {

common::Status Planner::Init() {
    auto st = astar_.Init();
    if (!st.ok()) {
        return st;
    }
    ok_ = true;
    return common::Status::OK();
}

common::Status Planner::ComputePath(const Costmap& costmap, Waypoint2D start,
                                    Waypoint2D goal,
                                    std::vector<Waypoint2D>* out_path) const {
    if (!ok_) {
        return common::Status::Error("planner not initialized");
    }
    auto st = astar_.Plan(costmap, start, goal, out_path);
    if (!st.ok() || out_path->size() < 3) {
        return st;
    }
    // Single collision-safe Laplacian smoothing pass preserving endpoints.
    std::vector<Waypoint2D> smoothed = *out_path;
    for (size_t i = 1; i + 1 < out_path->size(); ++i) {
        const double sx =
            0.25 * (*out_path)[i - 1].x + 0.5 * (*out_path)[i].x +
            0.25 * (*out_path)[i + 1].x;
        const double sy =
            0.25 * (*out_path)[i - 1].y + 0.5 * (*out_path)[i].y +
            0.25 * (*out_path)[i + 1].y;
        int gx = 0, gy = 0;
        if (costmap.WorldToGrid(sx, sy, &gx, &gy) && !costmap.IsLethal(gx, gy)) {
            smoothed[i] = {sx, sy};
        }
    }
    *out_path = std::move(smoothed);
    return common::Status::OK();
}

}  // namespace robot
}  // namespace autoloop
