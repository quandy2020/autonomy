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
 * @file planner.hpp
 * @brief L0 high-level planner operating natively on automsgs Point and nav_msgs::Path.
 */

#include "automsgs/msgs/geometry_msgs/point.pb.h"
#include "automsgs/msgs/nav_msgs/path.pb.h"
#include "common/base/status.hpp"
#include "robot/navigation/costmap/costmap.hpp"
#include "robot/navigation/planner/astar_planner.hpp"

namespace autoloop {
namespace robot {

class Planner {
public:
    common::Status Init();

    /**
     * @brief Plan and smooth an automsgs nav_msgs::Path from start to goal on costmap.
     */
    common::Status ComputePath(
        const Costmap& costmap,
        const automsgs::msgs::geometry_msgs::Point& start,
        const automsgs::msgs::geometry_msgs::Point& goal,
        automsgs::msgs::nav_msgs::Path* out_path) const;

    bool ok() const { return ok_; }

private:
    AstarPlanner astar_;
    bool ok_{false};
};

}  // namespace robot
}  // namespace autoloop
