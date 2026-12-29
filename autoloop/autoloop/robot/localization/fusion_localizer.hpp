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
 * @file fusion_localizer.hpp
 * @brief L0 fusion localizer combining odometry prediction with map-match correction & quality floor.
 */

#include <utility>
#include <vector>

#include "common/base/status.hpp"
#include "robot/localization/map_matcher.hpp"
#include "robot/localization/odometry_fusion.hpp"

namespace autoloop {
namespace robot {

class FusionLocalizer {
public:
    common::Status Init();
    common::Status SetMap(OccupancyMap2D map);

    common::Status Predict(int64_t mono_ns, double wheel_vx, double wheel_wz,
                           double imu_gz, bool has_imu = true);

    /**
     * @brief Correct pose with scan match using innovation gating and update quality [0, 1].
     */
    common::Status CorrectWithScan(
        const std::vector<std::pair<double, double>>& scan_xy,
        double max_innovation_m = 1.0);

    const Pose2DState& pose() const { return odom_.state(); }
    double quality() const { return quality_; }
    bool degraded(double floor = 0.3) const { return quality_ < floor; }
    bool ok() const { return ok_; }

private:
    OdometryFusion odom_;
    MapMatcher matcher_;
    double quality_{1.0};
    bool ok_{false};
};

}  // namespace robot
}  // namespace autoloop
