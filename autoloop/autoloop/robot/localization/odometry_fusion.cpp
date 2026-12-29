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
 * @file odometry_fusion.cpp
 * @brief L0 wheel + IMU 2D odometry fusion.
 */

#include "robot/localization/odometry_fusion.hpp"

#include <algorithm>
#include <cmath>

namespace autoloop {
namespace robot {

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

double OdometryFusion::WrapAngle(double a) {
    while (a > kPi) a -= 2.0 * kPi;
    while (a < -kPi) a += 2.0 * kPi;
    return a;
}

common::Status OdometryFusion::Init() { return Init(0.8, 0.01); }

common::Status OdometryFusion::Init(double imu_yaw_weight,
                                    double drift_var_per_meter) {
    if (!std::isfinite(imu_yaw_weight) || imu_yaw_weight < 0.0 ||
        imu_yaw_weight > 1.0 || drift_var_per_meter < 0.0) {
        return common::Status::Error("invalid odometry fusion params");
    }
    imu_yaw_weight_ = imu_yaw_weight;
    drift_var_per_meter_ = drift_var_per_meter;
    state_ = Pose2DState{};
    has_stamp_ = false;
    ok_ = true;
    return common::Status::OK();
}

void OdometryFusion::Reset(const Pose2DState& pose) {
    state_ = pose;
    state_.yaw = WrapAngle(state_.yaw);
    has_stamp_ = pose.mono_ns > 0;
}

common::Status OdometryFusion::Update(int64_t mono_ns, double wheel_vx,
                                      double wheel_wz, double imu_gz,
                                      bool has_imu) {
    if (!ok_) {
        return common::Status::Error("odometry fusion not initialized");
    }
    if (!std::isfinite(wheel_vx) || !std::isfinite(wheel_wz) ||
        (has_imu && !std::isfinite(imu_gz)) || mono_ns <= 0) {
        return common::Status::Error("invalid odometry measurement");
    }
    if (!has_stamp_) {
        state_.mono_ns = mono_ns;
        state_.vx = wheel_vx;
        state_.wz = has_imu ? (imu_yaw_weight_ * imu_gz +
                               (1.0 - imu_yaw_weight_) * wheel_wz)
                            : wheel_wz;
        has_stamp_ = true;
        return common::Status::OK();
    }
    if (mono_ns < state_.mono_ns) {
        return common::Status::Error("non-monotonic odometry timestamp");
    }
    const double dt =
        static_cast<double>(mono_ns - state_.mono_ns) * 1e-9;
    const double fused_wz =
        has_imu
            ? (imu_yaw_weight_ * imu_gz + (1.0 - imu_yaw_weight_) * wheel_wz)
            : wheel_wz;

    // RK2 midpoint integration reduces heading integration drift on curves.
    const double mid_yaw = state_.yaw + 0.5 * fused_wz * dt;
    const double ds = wheel_vx * dt;
    state_.x += ds * std::cos(mid_yaw);
    state_.y += ds * std::sin(mid_yaw);
    state_.yaw = WrapAngle(state_.yaw + fused_wz * dt);
    state_.vx = wheel_vx;
    state_.wz = fused_wz;
    state_.pos_variance += std::abs(ds) * drift_var_per_meter_;
    state_.mono_ns = mono_ns;
    return common::Status::OK();
}

}  // namespace robot
}  // namespace autoloop
