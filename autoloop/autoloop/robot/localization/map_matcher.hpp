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
 * @brief L0 correlative 2D scan-to-grid map matcher with quality score in [0, 1].
 */

#include <cstdint>
#include <utility>
#include <vector>

#include "common/base/status.hpp"
#include "robot/localization/odometry_fusion.hpp"

namespace autoloop {
namespace robot {

struct OccupancyMap2D {
    int width{0};
    int height{0};
    double resolution_m{0.1};
    double origin_x{0.0};
    double origin_y{0.0};
    std::vector<uint8_t> cells;  ///< 0 = free, >=100 = occupied.
};

struct MatchResult {
    Pose2DState refined_pose{};
    double score{0.0};  ///< Fraction of scan endpoints matching occupied cells [0, 1].
    bool converged{false};
};

class MapMatcher {
public:
    common::Status Init();
    common::Status SetMap(OccupancyMap2D map);

    /**
     * @brief Correlative local search around initial_pose against occupancy map.
     * @param [in] scan_xy: Scan endpoints in robot base frame (meters).
     */
    common::Status Match(const Pose2DState& initial_pose,
                         const std::vector<std::pair<double, double>>& scan_xy,
                         MatchResult* result, double search_xy_m = 0.2,
                         double search_yaw_rad = 0.1) const;

    bool ok() const { return ok_; }
    bool has_map() const { return !map_.cells.empty(); }

private:
    double ScorePose(double x, double y, double yaw,
                     const std::vector<std::pair<double, double>>& scan_xy) const;

    OccupancyMap2D map_{};
    bool ok_{false};
};

}  // namespace robot
}  // namespace autoloop
