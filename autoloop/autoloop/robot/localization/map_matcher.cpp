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
 * @file map_matcher.cpp
 * @brief L0 correlative 2D scan-to-grid map matching (automsgs OccupancyGrid).
 */

#include "robot/localization/map_matcher.hpp"

#include <algorithm>
#include <cmath>

#include "common/base/automsgs_util.hpp"

namespace autoloop {
namespace robot {

common::Status MapMatcher::Init() {
    ok_ = true;
    return common::Status::OK();
}

common::Status MapMatcher::SetMap(automsgs::msgs::map_msgs::OccupancyGrid map) {
    const auto& info = map.info();
    const size_t expected =
        static_cast<size_t>(info.width()) * static_cast<size_t>(info.height());
    if (info.width() == 0 || info.height() == 0 || info.resolution() <= 0.0f ||
        static_cast<size_t>(map.data_size()) != expected) {
        return common::Status::Error("invalid occupancy map");
    }
    map_ = std::move(map);
    ok_ = true;
    return common::Status::OK();
}

double MapMatcher::ScorePose(
    double x, double y, double yaw,
    const std::vector<automsgs::msgs::geometry_msgs::Point>& scan_pts) const {
    if (scan_pts.empty() || map_.data_size() == 0) {
        return 0.0;
    }
    const auto& info = map_.info();
    const double res = static_cast<double>(info.resolution());
    const double ox = info.origin().position().x();
    const double oy = info.origin().position().y();
    const int w = static_cast<int>(info.width());
    const int h = static_cast<int>(info.height());
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    size_t hits = 0;
    for (const auto& pt : scan_pts) {
        const double wx = x + c * pt.x() - s * pt.y();
        const double wy = y + s * pt.x() + c * pt.y();
        const int gx = static_cast<int>(std::floor((wx - ox) / res));
        const int gy = static_cast<int>(std::floor((wy - oy) / res));
        if (gx < 0 || gy < 0 || gx >= w || gy >= h) {
            continue;
        }
        if (map_.data(gy * w + gx) >= 50) {
            ++hits;
        }
    }
    return static_cast<double>(hits) / static_cast<double>(scan_pts.size());
}

common::Status MapMatcher::Match(
    const automsgs::msgs::nav_msgs::Odometry& initial_pose,
    const std::vector<automsgs::msgs::geometry_msgs::Point>& scan_pts,
    MatchResult* result, double search_xy_m, double search_yaw_rad) const {
    if (!ok_) {
        return common::Status::Error("map matcher not initialized");
    }
    if (result == nullptr || scan_pts.empty() || map_.data_size() == 0) {
        return common::Status::Error("missing map, scan, or result");
    }
    const double step_xy = static_cast<double>(map_.info().resolution());
    const double step_yaw = 0.05;
    const int n_xy =
        std::max(0, static_cast<int>(std::round(search_xy_m / step_xy)));
    const int n_yaw =
        std::max(0, static_cast<int>(std::round(search_yaw_rad / step_yaw)));

    const auto& init_p = initial_pose.pose().pose().pose();
    const double init_x = init_p.position().x();
    const double init_y = init_p.position().y();
    const double init_yaw = common::YawFromQuaternion(init_p.orientation());

    MatchResult best;
    best.refined_pose = initial_pose;
    best.score = ScorePose(init_x, init_y, init_yaw, scan_pts);

    for (int iy = -n_yaw; iy <= n_yaw; ++iy) {
        const double cyaw = init_yaw + iy * step_yaw;
        for (int dx = -n_xy; dx <= n_xy; ++dx) {
            const double cx = init_x + dx * step_xy;
            for (int dy = -n_xy; dy <= n_xy; ++dy) {
                const double cy = init_y + dy * step_xy;
                const double sc = ScorePose(cx, cy, cyaw, scan_pts);
                if (sc > best.score) {
                    best.score = sc;
                    auto* bp = best.refined_pose.mutable_pose()
                                   ->mutable_pose()
                                   ->mutable_pose();
                    bp->mutable_position()->set_x(cx);
                    bp->mutable_position()->set_y(cy);
                    common::SetYawQuaternion(bp->mutable_orientation(), cyaw);
                }
            }
        }
    }
    best.converged = best.score >= 0.5;
    *result = std::move(best);
    return common::Status::OK();
}

}  // namespace robot
}  // namespace autoloop
