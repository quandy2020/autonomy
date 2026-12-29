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
 * @file imu_driver.hpp
 * @brief L0 IMU driver with bias compensation, saturation/NaN guards, and gravity sanity check.
 */

#include <cstdint>

#include "common/base/status.hpp"

namespace autoloop {
namespace robot {

struct ImuSample {
    int64_t mono_ns{0};
    double ax{0.0}, ay{0.0}, az{9.80665};  ///< Linear acceleration (m/s^2).
    double gx{0.0}, gy{0.0}, gz{0.0};      ///< Angular velocity (rad/s).
};

struct ImuConfig {
    double gyro_bias_z{0.0};
    double max_accel_mps2{80.0};
    double max_gyro_rps{15.0};
    int64_t watchdog_timeout_ns{50'000'000};  ///< 50 ms (20 Hz minimum).
};

class ImuDriver {
public:
    common::Status Init();
    common::Status Init(const ImuConfig& cfg);

    /**
     * @brief Validate finite bounds, remove gyro bias, and update yaw integration health.
     */
    common::Status Process(const ImuSample& raw, ImuSample* calibrated);

    bool IsHealthy(int64_t now_mono_ns) const;
    bool ok() const { return ok_; }
    uint64_t samples_processed() const { return samples_; }
    uint64_t fault_count() const { return faults_; }

private:
    ImuConfig cfg_{};
    int64_t last_ns_{0};
    uint64_t samples_{0};
    uint64_t faults_{0};
    bool ok_{false};
};

}  // namespace robot
}  // namespace autoloop
