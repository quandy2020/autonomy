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
 * @file odometry_fusion.hpp
 * @brief L0 wheel + IMU 2D odometry fusion with midpoint integration and yaw complementary filter.
 */

#include <cstdint>

#include "common/base/status.hpp"

namespace autoloop {
namespace robot {

struct Pose2DState {
    double x{0.0};
    double y{0.0};
    double yaw{0.0};
    double vx{0.0};
    double wz{0.0};
    double pos_variance{0.0};
    int64_t mono_ns{0};
};

class OdometryFusion {
public:
    common::Status Init();
    common::Status Init(double imu_yaw_weight, double drift_var_per_meter = 0.01);

    /// Reset pose estimate cleanly (e.g., on relocalization).
    void Reset(const Pose2DState& pose);

    /**
     * @brief Fuse wheel linear/angular velocity with IMU gyro_z over monotonic step.
     */
    common::Status Update(int64_t mono_ns, double wheel_vx, double wheel_wz,
                          double imu_gz, bool has_imu = true);

    const Pose2DState& state() const { return state_; }
    bool ok() const { return ok_; }

private:
    static double WrapAngle(double a);

    double imu_yaw_weight_{0.8};
    double drift_var_per_meter_{0.01};
    Pose2DState state_{};
    bool has_stamp_{false};
    bool ok_{false};
};

}  // namespace robot
}  // namespace autoloop
