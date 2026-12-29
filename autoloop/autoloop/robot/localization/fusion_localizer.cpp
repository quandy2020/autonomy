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
 * @file fusion_localizer.cpp
 * @brief L0 odometry + map-match fusion localizer with innovation gating.
 */

#include "robot/localization/fusion_localizer.hpp"

#include <cmath>
#include <utility>

namespace autoloop {
namespace robot {

common::Status FusionLocalizer::Init() {
    auto s1 = odom_.Init();
    if (!s1.ok()) return s1;
    auto s2 = matcher_.Init();
    if (!s2.ok()) return s2;
    quality_ = 1.0;
    ok_ = true;
    return common::Status::OK();
}

common::Status FusionLocalizer::SetMap(OccupancyMap2D map) {
    return matcher_.SetMap(std::move(map));
}

common::Status FusionLocalizer::Predict(int64_t mono_ns, double wheel_vx,
                                        double wheel_wz, double imu_gz,
                                        bool has_imu) {
    if (!ok_) {
        return common::Status::Error("fusion localizer not initialized");
    }
    return odom_.Update(mono_ns, wheel_vx, wheel_wz, imu_gz, has_imu);
}

common::Status FusionLocalizer::CorrectWithScan(
    const std::vector<std::pair<double, double>>& scan_xy,
    double max_innovation_m) {
    if (!ok_) {
        return common::Status::Error("fusion localizer not initialized");
    }
    MatchResult res;
    auto st = matcher_.Match(odom_.state(), scan_xy, &res);
    if (!st.ok()) {
        quality_ = 0.0;
        return st;
    }
    quality_ = res.score;
    const auto cur = odom_.state();
    const double dx = res.refined_pose.x - cur.x;
    const double dy = res.refined_pose.y - cur.y;
    const double innov = std::hypot(dx, dy);
    if (!res.converged || innov > max_innovation_m) {
        return common::Status::Error("scan match rejected by innovation gate");
    }
    // Kalman-like blend weighted by match quality.
    const double alpha = std::min(0.8, std::max(0.2, res.score));
    Pose2DState fused = cur;
    fused.x = cur.x + alpha * dx;
    fused.y = cur.y + alpha * dy;
    fused.yaw = cur.yaw + alpha * (res.refined_pose.yaw - cur.yaw);
    fused.pos_variance *= (1.0 - alpha);
    odom_.Reset(fused);
    return common::Status::OK();
}

}  // namespace robot
}  // namespace autoloop
