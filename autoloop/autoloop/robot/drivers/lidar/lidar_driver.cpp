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
 * @brief L0 LiDAR driver operating natively on automsgs::msgs::sensor_msgs::LaserScan.
 */

#include "robot/drivers/lidar/lidar_driver.hpp"

#include <cmath>

#include "common/base/automsgs_util.hpp"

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

common::Status LidarDriver::ProcessScan(
    const automsgs::msgs::sensor_msgs::LaserScan& scan,
    std::vector<automsgs::msgs::geometry_msgs::Point>* out_points) {
    if (!ok_) {
        return common::Status::Error("lidar driver not initialized");
    }
    if (out_points == nullptr || scan.ranges_size() == 0) {
        return common::Status::Error("empty scan or null output");
    }
    const int64_t stamp_ns = common::HeaderStampNs(scan.header());
    if (stamp_ns <= 0 || (last_scan_ns_ > 0 && stamp_ns < last_scan_ns_)) {
        return common::Status::Error("non-monotonic lidar timestamp");
    }
    if (!std::isfinite(scan.angle_min()) ||
        !std::isfinite(scan.angle_increment())) {
        return common::Status::Error("non-finite lidar angles");
    }

    out_points->clear();
    out_points->reserve(static_cast<size_t>(scan.ranges_size()));
    const bool has_intensity = (scan.intensities_size() == scan.ranges_size());
    for (int i = 0; i < scan.ranges_size(); ++i) {
        const double r = static_cast<double>(scan.ranges(i));
        const double inten =
            has_intensity ? static_cast<double>(scan.intensities(i)) : 1.0;
        if (!std::isfinite(r) || r < cfg_.min_range_m || r > cfg_.max_range_m ||
            !std::isfinite(inten) || inten < cfg_.min_intensity) {
            ++rejected_beams_;
            continue;
        }
        const double angle = static_cast<double>(scan.angle_min()) +
                             static_cast<double>(i) *
                                 static_cast<double>(scan.angle_increment());
        out_points->push_back(
            common::MakePoint(r * std::cos(angle), r * std::sin(angle), inten));
    }
    last_scan_ns_ = stamp_ns;
    ++valid_scans_;
    return common::Status::OK();
}

bool LidarDriver::IsHealthy(int64_t now_mono_ns) const {
    return ok_ && last_scan_ns_ > 0 && now_mono_ns >= last_scan_ns_ &&
           (now_mono_ns - last_scan_ns_) <= cfg_.watchdog_timeout_ns;
}

}  // namespace robot
}  // namespace autoloop
