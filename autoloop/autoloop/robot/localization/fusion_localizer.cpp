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
 * @brief L0 odometry + map-match fusion localizer (automsgs Odometry + OccupancyGrid).
 */

#include "robot/localization/fusion_localizer.hpp"

#include <algorithm>
#include <cmath>

#include "common/base/automsgs_util.hpp"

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

common::Status FusionLocalizer::SetMap(
    automsgs::msgs::map_msgs::OccupancyGrid map) {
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
    const std::vector<automsgs::msgs::geometry_msgs::Point>& scan_pts,
    double max_innovation_m) {
    if (!ok_) {
        return common::Status::Error("fusion localizer not initialized");
    }
    MatchResult res;
    auto st = matcher_.Match(odom_.state(), scan_pts, &res);
    if (!st.ok()) {
        quality_ = 0.0;
        return st;
    }
    quality_ = res.score;
    const auto cur = odom_.state();
    const auto& cur_p = cur.pose().pose().pose();
    const auto& ref_p = res.refined_pose.pose().pose().pose();
    const double dx = ref_p.position().x() - cur_p.position().x();
    const double dy = ref_p.position().y() - cur_p.position().y();
    const double innov = std::hypot(dx, dy);
    if (!res.converged || innov > max_innovation_m) {
        return common::Status::Error("scan match rejected by innovation gate");
    }
    const double alpha = std::min(0.8, std::max(0.2, res.score));
    automsgs::msgs::nav_msgs::Odometry fused = cur;
    auto* fp = fused.mutable_pose()->mutable_pose()->mutable_pose();
    fp->mutable_position()->set_x(cur_p.position().x() + alpha * dx);
    fp->mutable_position()->set_y(cur_p.position().y() + alpha * dy);
    const double cur_yaw = common::YawFromQuaternion(cur_p.orientation());
    const double ref_yaw = common::YawFromQuaternion(ref_p.orientation());
    common::SetYawQuaternion(fp->mutable_orientation(),
                             cur_yaw + alpha * (ref_yaw - cur_yaw));
    if (fused.pose().covariance_size() >= 8) {
        const double v = fused.pose().covariance(0) * (1.0 - alpha);
        fused.mutable_pose()->set_covariance(0, v);
        fused.mutable_pose()->set_covariance(7, v);
    }
    odom_.Reset(fused);
    return common::Status::OK();
}

}  // namespace robot
}  // namespace autoloop
