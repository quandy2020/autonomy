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
 * @file astar_planner.hpp
 * @brief L0 8-connected octile-heuristic A* global path planner on Costmap.
 */

#include <utility>
#include <vector>

#include "common/base/status.hpp"
#include "robot/navigation/costmap/costmap.hpp"

namespace autoloop {
namespace robot {

struct Waypoint2D {
    double x{0.0};
    double y{0.0};
};

class AstarPlanner {
public:
    common::Status Init();

    /**
     * @brief Plan a collision-free path in world coordinates with bounded node expansions.
     */
    common::Status Plan(const Costmap& costmap, Waypoint2D start,
                        Waypoint2D goal, std::vector<Waypoint2D>* out_path,
                        size_t max_expansions = 50000) const;

    bool ok() const { return ok_; }

private:
    bool ok_{false};
};

}  // namespace robot
}  // namespace autoloop
