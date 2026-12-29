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
 * @file lidar_driver.cpp
 * @brief L0 LiDAR driver: monotonic stamp guard, finite/range filter, and 2D projection.
 */

#include "robot/drivers/lidar/lidar_driver.hpp"

#include <cmath>

namespace autoloop {
namespace robot {

common::Status LidarDriver::Init() { return Init(LidarConfig{}); }

common::Status LidarDriver::Init(const LidarConfig& cfg) {
    if (cfg.min_range_m < 0.0 || cfg.max_range_m <= cfg.min_range_m ||
        cfg.watchdog_timeout_ns <= 0) {
        return common::Status::Error("invalid lidar config");
    }
    cfg_ = cfg;
    last_scan_ns_ = 0;
    valid_scans_ = 0;
    rejected_beams_ = 0;
    ok_ = true;
    return common::Status::OK();
}

common::Status LidarDriver::ProcessScan(const LaserScan& scan,
                                        std::vector<Point2D>* out_points) {
    if (!ok_) {
        return common::Status::Error("lidar driver not initialized");
    }
    if (out_points == nullptr || scan.ranges.empty()) {
        return common::Status::Error("empty scan or null output");
    }
    if (scan.mono_ns <= 0 ||
        (last_scan_ns_ > 0 && scan.mono_ns < last_scan_ns_)) {
        return common::Status::Error("non-monotonic lidar timestamp");
    }
    if (!std::isfinite(scan.angle_min_rad) ||
        !std::isfinite(scan.angle_increment_rad)) {
        return common::Status::Error("non-finite lidar angles");
    }

    out_points->clear();
    out_points->reserve(scan.ranges.size());
    const bool has_intensity = scan.intensities.size() == scan.ranges.size();
    for (size_t i = 0; i < scan.ranges.size(); ++i) {
        const double r = scan.ranges[i];
        const double inten = has_intensity ? scan.intensities[i] : 1.0;
        if (!std::isfinite(r) || r < cfg_.min_range_m || r > cfg_.max_range_m ||
            !std::isfinite(inten) || inten < cfg_.min_intensity) {
            ++rejected_beams_;
            continue;
        }
        const double angle =
            scan.angle_min_rad + static_cast<double>(i) * scan.angle_increment_rad;
        out_points->push_back(
            {r * std::cos(angle), r * std::sin(angle), inten});
    }
    last_scan_ns_ = scan.mono_ns;
    ++valid_scans_;
    return common::Status::OK();
}

bool LidarDriver::IsHealthy(int64_t now_mono_ns) const {
    return ok_ && last_scan_ns_ > 0 && now_mono_ns >= last_scan_ns_ &&
           (now_mono_ns - last_scan_ns_) <= cfg_.watchdog_timeout_ns;
}

}  // namespace robot
}  // namespace autoloop
