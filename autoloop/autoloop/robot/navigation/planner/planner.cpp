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
 * @brief L0 planner combining A* global search with collision-checked smoothing (automsgs Path).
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

common::Status Planner::ComputePath(
    const Costmap& costmap, const automsgs::msgs::geometry_msgs::Point& start,
    const automsgs::msgs::geometry_msgs::Point& goal,
    automsgs::msgs::nav_msgs::Path* out_path) const {
    if (!ok_) {
        return common::Status::Error("planner not initialized");
    }
    auto st = astar_.Plan(costmap, start, goal, out_path);
    if (!st.ok() || out_path->poses_size() < 3) {
        return st;
    }
    automsgs::msgs::nav_msgs::Path smoothed = *out_path;
    for (int i = 1; i + 1 < out_path->poses_size(); ++i) {
        const auto& prev = out_path->poses(i - 1).pose().position();
        const auto& cur = out_path->poses(i).pose().position();
        const auto& next = out_path->poses(i + 1).pose().position();
        const double sx = 0.25 * prev.x() + 0.5 * cur.x() + 0.25 * next.x();
        const double sy = 0.25 * prev.y() + 0.5 * cur.y() + 0.25 * next.y();
        int gx = 0, gy = 0;
        if (costmap.WorldToGrid(sx, sy, &gx, &gy) && !costmap.IsLethal(gx, gy)) {
            auto* p = smoothed.mutable_poses(i)->mutable_pose()->mutable_position();
            p->set_x(sx);
            p->set_y(sy);
        }
    }
    *out_path = std::move(smoothed);
    return common::Status::OK();
}

}  // namespace robot
}  // namespace autoloop
