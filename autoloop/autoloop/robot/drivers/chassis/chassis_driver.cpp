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
 * @brief L0 differential-drive chassis kinematics and safety limiter.
 */

#include "robot/drivers/chassis/chassis_driver.hpp"

#include <algorithm>
#include <cmath>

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
    last_cmd_ = Twist2D{};
    estop_ = false;
    ok_ = true;
    return common::Status::OK();
}

void ChassisDriver::SetEstop(bool active) {
    estop_ = active;
    if (estop_) {
        last_cmd_ = Twist2D{};
    }
}

common::Status ChassisDriver::ApplyCommand(const Twist2D& desired,
                                           double dt_sec, Twist2D* safe_cmd,
                                           WheelVelocities* wheel_cmd) {
    if (!ok_) {
        return common::Status::Error("chassis driver not initialized");
    }
    if (safe_cmd == nullptr || !std::isfinite(dt_sec) || dt_sec <= 0.0) {
        return common::Status::Error("invalid command args");
    }
    if (!std::isfinite(desired.vx) || !std::isfinite(desired.wz)) {
        // Fail-closed: non-finite control command forces zero stop.
        last_cmd_ = Twist2D{};
        *safe_cmd = last_cmd_;
        if (wheel_cmd != nullptr) {
            *wheel_cmd = WheelVelocities{};
        }
        return common::Status::Error("non-finite twist command");
    }
    if (estop_) {
        last_cmd_ = Twist2D{};
        *safe_cmd = last_cmd_;
        if (wheel_cmd != nullptr) {
            *wheel_cmd = WheelVelocities{};
        }
        return common::Status::OK();
    }

    const double clamped_vx = std::clamp(desired.vx, -cfg_.max_linear_mps,
                                         cfg_.max_linear_mps);
    const double clamped_wz = std::clamp(desired.wz, -cfg_.max_angular_rps,
                                         cfg_.max_angular_rps);
    const double max_dv = cfg_.max_linear_accel_mps2 * dt_sec;
    const double max_dw = cfg_.max_angular_accel_rps2 * dt_sec;

    Twist2D out;
    out.vx = last_cmd_.vx +
             std::clamp(clamped_vx - last_cmd_.vx, -max_dv, max_dv);
    out.wz = last_cmd_.wz +
             std::clamp(clamped_wz - last_cmd_.wz, -max_dw, max_dw);
    last_cmd_ = out;
    *safe_cmd = out;

    if (wheel_cmd != nullptr) {
        const double half_b = 0.5 * cfg_.wheel_base_m;
        wheel_cmd->left_mps = out.vx - out.wz * half_b;
        wheel_cmd->right_mps = out.vx + out.wz * half_b;
    }
    return common::Status::OK();
}

Twist2D ChassisDriver::ForwardKinematics(
    const WheelVelocities& measured) const {
    Twist2D t;
    t.vx = 0.5 * (measured.left_mps + measured.right_mps);
    t.wz = (measured.right_mps - measured.left_mps) / cfg_.wheel_base_m;
    return t;
}

}  // namespace robot
}  // namespace autoloop
