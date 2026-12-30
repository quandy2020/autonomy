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
 * @brief L0 wheel + IMU 2D odometry fusion (automsgs::msgs::nav_msgs::Odometry).
 */

#include "robot/localization/odometry_fusion.hpp"

#include <algorithm>
#include <cmath>

#include "common/base/automsgs_util.hpp"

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

void OdometryFusion::SetPosVariance(double v) {
    auto* cov = state_.mutable_pose()->mutable_covariance();
    while (cov->size() < 36) {
        cov->Add(0.0);
    }
    cov->Set(0, v);
    cov->Set(7, v);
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
    state_.Clear();
    state_.mutable_header()->set_frame_id("odom");
    state_.set_child_frame_id("base_link");
    common::SetYawQuaternion(
        state_.mutable_pose()->mutable_pose()->mutable_pose()->mutable_orientation(),
        0.0);
    SetPosVariance(0.0);
    last_mono_ns_ = 0;
    has_stamp_ = false;
    ok_ = true;
    return common::Status::OK();
}

void OdometryFusion::Reset(const automsgs::msgs::nav_msgs::Odometry& odom) {
    state_ = odom;
    const double yaw = WrapAngle(
        common::YawFromQuaternion(state_.pose().pose().pose().orientation()));
    common::SetYawQuaternion(
        state_.mutable_pose()->mutable_pose()->mutable_pose()->mutable_orientation(),
        yaw);
    if (state_.pose().covariance_size() < 36) {
        SetPosVariance(pos_variance());
    }
    last_mono_ns_ = common::HeaderStampNs(state_.header());
    has_stamp_ = last_mono_ns_ > 0;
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
    const double fused_wz =
        has_imu
            ? (imu_yaw_weight_ * imu_gz + (1.0 - imu_yaw_weight_) * wheel_wz)
            : wheel_wz;
    if (!has_stamp_) {
        last_mono_ns_ = mono_ns;
        common::SetHeaderStampNs(state_.mutable_header(), mono_ns, "odom");
        state_.mutable_twist()->mutable_twist()->mutable_linear()->set_x(
            wheel_vx);
        state_.mutable_twist()->mutable_twist()->mutable_angular()->set_z(
            fused_wz);
        has_stamp_ = true;
        return common::Status::OK();
    }
    if (mono_ns < last_mono_ns_) {
        return common::Status::Error("non-monotonic odometry timestamp");
    }
    const double dt = static_cast<double>(mono_ns - last_mono_ns_) * 1e-9;

    auto* pose = state_.mutable_pose()->mutable_pose()->mutable_pose();
    const double cur_yaw = common::YawFromQuaternion(pose->orientation());
    const double mid_yaw = cur_yaw + 0.5 * fused_wz * dt;
    const double ds = wheel_vx * dt;

    pose->mutable_position()->set_x(pose->position().x() +
                                    ds * std::cos(mid_yaw));
    pose->mutable_position()->set_y(pose->position().y() +
                                    ds * std::sin(mid_yaw));
    common::SetYawQuaternion(pose->mutable_orientation(),
                             WrapAngle(cur_yaw + fused_wz * dt));

    state_.mutable_twist()->mutable_twist()->mutable_linear()->set_x(wheel_vx);
    state_.mutable_twist()->mutable_twist()->mutable_angular()->set_z(fused_wz);
    SetPosVariance(pos_variance() + std::abs(ds) * drift_var_per_meter_);
    common::SetHeaderStampNs(state_.mutable_header(), mono_ns, "odom");
    last_mono_ns_ = mono_ns;
    return common::Status::OK();
}

}  // namespace robot
}  // namespace autoloop
