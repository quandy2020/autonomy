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
 * @file lidar_driver.hpp
 * @brief L0 LiDAR scan driver with range/intensity validation, polar->2D conversion, and watchdog.
 */

#include <cstdint>
#include <vector>

#include "common/base/status.hpp"
#include "robot/drivers/lidar/lidar_config.hpp"

namespace autoloop {
namespace robot {

struct LaserScan {
    int64_t mono_ns{0};
    double angle_min_rad{0.0};
    double angle_increment_rad{0.0};
    std::vector<double> ranges;
    std::vector<double> intensities;
};

struct Point2D {
    double x{0.0};
    double y{0.0};
    double intensity{0.0};
};

class LidarDriver {
public:
    common::Status Init();
    common::Status Init(const LidarConfig& cfg);

    /**
     * @brief Validate monotonic stamp, filter NaN/Inf/out-of-range beams, and project to 2D.
     */
    common::Status ProcessScan(const LaserScan& scan,
                               std::vector<Point2D>* out_points);

    /// True if last valid scan arrived within watchdog_timeout_ns.
    bool IsHealthy(int64_t now_mono_ns) const;

    bool ok() const { return ok_; }
    uint64_t valid_scans() const { return valid_scans_; }
    uint64_t rejected_beams() const { return rejected_beams_; }
    int64_t last_scan_ns() const { return last_scan_ns_; }

private:
    LidarConfig cfg_{};
    bool ok_{false};
    int64_t last_scan_ns_{0};
    uint64_t valid_scans_{0};
    uint64_t rejected_beams_{0};
};

}  // namespace robot
}  // namespace autoloop
