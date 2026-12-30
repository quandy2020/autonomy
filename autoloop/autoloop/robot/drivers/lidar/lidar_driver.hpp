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
 * @brief L0 LiDAR driver operating natively on automsgs::msgs::sensor_msgs::LaserScan
 *        and geometry_msgs::Point.
 */

#include <cstdint>
#include <vector>

#include "automsgs/msgs/geometry_msgs/point.pb.h"
#include "automsgs/msgs/sensor_msgs/laser_scan.pb.h"
#include "common/base/status.hpp"
#include "robot/drivers/lidar/lidar_config.hpp"

namespace autoloop {
namespace robot {

class LidarDriver {
public:
    common::Status Init();
    common::Status Init(const LidarConfig& cfg);

    /**
     * @brief Validate monotonic stamp, filter NaN/Inf/out-of-range beams, and project
     *        automsgs LaserScan to 2D automsgs geometry_msgs::Point (z stores intensity).
     */
    common::Status ProcessScan(
        const automsgs::msgs::sensor_msgs::LaserScan& scan,
        std::vector<automsgs::msgs::geometry_msgs::Point>* out_points);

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
