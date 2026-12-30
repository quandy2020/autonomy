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
 * @file map_matcher.hpp
 * @brief L0 correlative 2D scan-to-grid map matcher operating natively on
 *        automsgs OccupancyGrid, Odometry, and geometry_msgs::Point.
 */

#include <vector>

#include "automsgs/msgs/geometry_msgs/point.pb.h"
#include "automsgs/msgs/map_msgs/occupancy_grid.pb.h"
#include "automsgs/msgs/nav_msgs/odometry.pb.h"
#include "common/base/status.hpp"

namespace autoloop {
namespace robot {

struct MatchResult {
    automsgs::msgs::nav_msgs::Odometry refined_pose{};
    double score{0.0};  ///< Fraction of scan endpoints matching occupied cells [0, 1].
    bool converged{false};
};

class MapMatcher {
public:
    common::Status Init();
    common::Status SetMap(automsgs::msgs::map_msgs::OccupancyGrid map);

    /**
     * @brief Correlative local search around initial_pose against automsgs OccupancyGrid.
     */
    common::Status Match(
        const automsgs::msgs::nav_msgs::Odometry& initial_pose,
        const std::vector<automsgs::msgs::geometry_msgs::Point>& scan_pts,
        MatchResult* result, double search_xy_m = 0.2,
        double search_yaw_rad = 0.1) const;

    bool ok() const { return ok_; }
    bool has_map() const { return map_.data_size() > 0; }

private:
    double ScorePose(
        double x, double y, double yaw,
        const std::vector<automsgs::msgs::geometry_msgs::Point>& scan_pts)
        const;

    automsgs::msgs::map_msgs::OccupancyGrid map_{};
    bool ok_{false};
};

}  // namespace robot
}  // namespace autoloop
