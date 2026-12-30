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
 * @file chassis_driver.cpp
 * @brief L0 differential-drive chassis kinematics and safety limiter (automsgs Twist).
 */

#include "robot/drivers/chassis/chassis_driver.hpp"

#include <algorithm>
#include <cmath>

#include "common/base/automsgs_util.hpp"

namespace autoloop {
namespace robot {

common::Status ChassisDriver::Init() { return Init(ChassisConfig{}); }

common::Status ChassisDriver::Init(const ChassisConfig& cfg) {
    if (cfg.wheel_base_m <= 0.0 || cfg.wheel_radius_m <= 0.0 ||
        cfg.max_linear_mps <= 0.0 || cfg.max_angular_rps <= 0.0 ||
        cfg.max_linear_accel_mps2 <= 0.0 || cfg.max_angular_accel_rps2 <= 0.0) {
        return common::Status::Error("invalid chassis config");
    }
    cfg_ = cfg;
    last_cmd_.Clear();
    estop_ = false;
    ok_ = true;
    return common::Status::OK();
}

void ChassisDriver::SetEstop(bool active) {
    estop_ = active;
    if (estop_) {
        last_cmd_.Clear();
    }
}

common::Status ChassisDriver::ApplyCommand(
    const automsgs::msgs::geometry_msgs::Twist& desired, double dt_sec,
    automsgs::msgs::geometry_msgs::Twist* safe_cmd,
    WheelVelocities* wheel_cmd) {
    if (!ok_) {
        return common::Status::Error("chassis driver not initialized");
    }
    if (safe_cmd == nullptr || !std::isfinite(dt_sec) || dt_sec <= 0.0) {
        return common::Status::Error("invalid command args");
    }
    const double des_vx = desired.linear().x();
    const double des_wz = desired.angular().z();
    if (!std::isfinite(des_vx) || !std::isfinite(des_wz)) {
        last_cmd_.Clear();
        safe_cmd->Clear();
        if (wheel_cmd != nullptr) {
            *wheel_cmd = WheelVelocities{};
        }
        return common::Status::Error("non-finite twist command");
    }
    if (estop_) {
        last_cmd_.Clear();
        safe_cmd->Clear();
        if (wheel_cmd != nullptr) {
            *wheel_cmd = WheelVelocities{};
        }
        return common::Status::OK();
    }

    const double clamped_vx =
        std::clamp(des_vx, -cfg_.max_linear_mps, cfg_.max_linear_mps);
    const double clamped_wz =
        std::clamp(des_wz, -cfg_.max_angular_rps, cfg_.max_angular_rps);
    const double max_dv = cfg_.max_linear_accel_mps2 * dt_sec;
    const double max_dw = cfg_.max_angular_accel_rps2 * dt_sec;

    const double prev_vx = last_cmd_.linear().x();
    const double prev_wz = last_cmd_.angular().z();
    const double out_vx =
        prev_vx + std::clamp(clamped_vx - prev_vx, -max_dv, max_dv);
    const double out_wz =
        prev_wz + std::clamp(clamped_wz - prev_wz, -max_dw, max_dw);

    last_cmd_ = common::MakeTwist(out_vx, out_wz);
    *safe_cmd = last_cmd_;

    if (wheel_cmd != nullptr) {
        const double half_b = 0.5 * cfg_.wheel_base_m;
        wheel_cmd->left_mps = out_vx - out_wz * half_b;
        wheel_cmd->right_mps = out_vx + out_wz * half_b;
    }
    return common::Status::OK();
}

automsgs::msgs::geometry_msgs::Twist ChassisDriver::ForwardKinematics(
    const WheelVelocities& measured) const {
    const double vx = 0.5 * (measured.left_mps + measured.right_mps);
    const double wz =
        (measured.right_mps - measured.left_mps) / cfg_.wheel_base_m;
    return common::MakeTwist(vx, wz);
}

}  // namespace robot
}  // namespace autoloop
