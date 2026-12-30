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
 * @file chassis_driver.hpp
 * @brief L0 differential-drive chassis driver operating natively on automsgs::msgs::geometry_msgs::Twist.
 */

#include <cstdint>

#include "automsgs/msgs/geometry_msgs/twist.pb.h"
#include "common/base/status.hpp"

namespace autoloop {
namespace robot {

struct ChassisConfig {
    double wheel_base_m{0.45};
    double wheel_radius_m{0.10};
    double max_linear_mps{1.5};
    double max_angular_rps{2.0};
    double max_linear_accel_mps2{2.5};
    double max_angular_accel_rps2{4.0};
};

struct WheelVelocities {
    double left_mps{0.0};
    double right_mps{0.0};
};

class ChassisDriver {
public:
    common::Status Init();
    common::Status Init(const ChassisConfig& cfg);

    /// Engage or clear hardware/software emergency stop (fail-closed zero velocity).
    void SetEstop(bool active);
    bool estop_active() const { return estop_; }

    /**
     * @brief Enforce E-stop, finite checks, speed & acceleration limits on automsgs Twist.
     */
    common::Status ApplyCommand(
        const automsgs::msgs::geometry_msgs::Twist& desired, double dt_sec,
        automsgs::msgs::geometry_msgs::Twist* safe_cmd,
        WheelVelocities* wheel_cmd = nullptr);

    /// Forward kinematics from measured wheel velocities to automsgs body Twist.
    automsgs::msgs::geometry_msgs::Twist ForwardKinematics(
        const WheelVelocities& measured) const;

    bool ok() const { return ok_; }
    const automsgs::msgs::geometry_msgs::Twist& last_cmd() const {
        return last_cmd_;
    }

private:
    ChassisConfig cfg_{};
    automsgs::msgs::geometry_msgs::Twist last_cmd_{};
    bool estop_{false};
    bool ok_{false};
};

}  // namespace robot
}  // namespace autoloop
