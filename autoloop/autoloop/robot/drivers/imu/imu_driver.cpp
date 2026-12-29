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
 * @file imu_driver.cpp
 * @brief L0 IMU driver with finite/range fault detection and gyro bias removal.
 */

#include "robot/drivers/imu/imu_driver.hpp"

#include <cmath>

namespace autoloop {
namespace robot {

common::Status ImuDriver::Init() { return Init(ImuConfig{}); }

common::Status ImuDriver::Init(const ImuConfig& cfg) {
    if (cfg.max_accel_mps2 <= 0.0 || cfg.max_gyro_rps <= 0.0 ||
        cfg.watchdog_timeout_ns <= 0) {
        return common::Status::Error("invalid imu config");
    }
    cfg_ = cfg;
    last_ns_ = 0;
    samples_ = 0;
    faults_ = 0;
    ok_ = true;
    return common::Status::OK();
}

common::Status ImuDriver::Process(const ImuSample& raw, ImuSample* calibrated) {
    if (!ok_) {
        return common::Status::Error("imu driver not initialized");
    }
    if (calibrated == nullptr) {
        return common::Status::Error("null output");
    }
    if (raw.mono_ns <= 0 || (last_ns_ > 0 && raw.mono_ns < last_ns_)) {
        ++faults_;
        return common::Status::Error("non-monotonic imu timestamp");
    }
    const double vals[6] = {raw.ax, raw.ay, raw.az, raw.gx, raw.gy, raw.gz};
    for (double v : vals) {
        if (!std::isfinite(v)) {
            ++faults_;
            return common::Status::Error("non-finite imu measurement");
        }
    }
    const double accel_norm =
        std::sqrt(raw.ax * raw.ax + raw.ay * raw.ay + raw.az * raw.az);
    const double gyro_norm =
        std::sqrt(raw.gx * raw.gx + raw.gy * raw.gy + raw.gz * raw.gz);
    if (accel_norm > cfg_.max_accel_mps2 || gyro_norm > cfg_.max_gyro_rps) {
        ++faults_;
        return common::Status::Error("imu saturation exceeded");
    }
    *calibrated = raw;
    calibrated->gz = raw.gz - cfg_.gyro_bias_z;
    last_ns_ = raw.mono_ns;
    ++samples_;
    return common::Status::OK();
}

bool ImuDriver::IsHealthy(int64_t now_mono_ns) const {
    return ok_ && last_ns_ > 0 && now_mono_ns >= last_ns_ &&
           (now_mono_ns - last_ns_) <= cfg_.watchdog_timeout_ns;
}

}  // namespace robot
}  // namespace autoloop
