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
 * @brief L0 wheel + IMU 2D odometry fusion operating natively on automsgs::msgs::nav_msgs::Odometry.
 */

#include <cstdint>

#include "automsgs/msgs/nav_msgs/odometry.pb.h"
#include "common/base/status.hpp"

namespace autoloop {
namespace robot {

class OdometryFusion {
public:
    common::Status Init();
    common::Status Init(double imu_yaw_weight, double drift_var_per_meter = 0.01);

    /// Reset odometry estimate cleanly (e.g., on relocalization).
    void Reset(const automsgs::msgs::nav_msgs::Odometry& odom);

    /**
     * @brief Fuse wheel linear/angular velocity with IMU gyro_z over monotonic step.
     */
    common::Status Update(int64_t mono_ns, double wheel_vx, double wheel_wz,
                          double imu_gz, bool has_imu = true);

    const automsgs::msgs::nav_msgs::Odometry& state() const { return state_; }
    double pos_variance() const {
        return state_.pose().covariance_size() > 0 ? state_.pose().covariance(0)
                                                   : 0.0;
    }
    bool ok() const { return ok_; }

private:
    static double WrapAngle(double a);
    void SetPosVariance(double v);

    double imu_yaw_weight_{0.8};
    double drift_var_per_meter_{0.01};
    automsgs::msgs::nav_msgs::Odometry state_{};
    int64_t last_mono_ns_{0};
    bool has_stamp_{false};
    bool ok_{false};
};

}  // namespace robot
}  // namespace autoloop
