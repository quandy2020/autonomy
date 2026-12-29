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
 * @brief L0 correlative 2D scan-to-grid map matching.
 */

#include "robot/localization/map_matcher.hpp"

#include <cmath>
#include <utility>

namespace autoloop {
namespace robot {

common::Status MapMatcher::Init() {
    ok_ = true;
    return common::Status::OK();
}

common::Status MapMatcher::SetMap(OccupancyMap2D map) {
    if (map.width <= 0 || map.height <= 0 || map.resolution_m <= 0.0 ||
        map.cells.size() !=
            static_cast<size_t>(map.width) * static_cast<size_t>(map.height)) {
        return common::Status::Error("invalid occupancy map");
    }
    map_ = std::move(map);
    ok_ = true;
    return common::Status::OK();
}

double MapMatcher::ScorePose(
    double x, double y, double yaw,
    const std::vector<std::pair<double, double>>& scan_xy) const {
    if (scan_xy.empty() || map_.cells.empty()) {
        return 0.0;
    }
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    size_t hits = 0;
    for (const auto& [px, py] : scan_xy) {
        const double wx = x + c * px - s * py;
        const double wy = y + s * px + c * py;
        const int gx =
            static_cast<int>(std::floor((wx - map_.origin_x) / map_.resolution_m));
        const int gy =
            static_cast<int>(std::floor((wy - map_.origin_y) / map_.resolution_m));
        if (gx < 0 || gy < 0 || gx >= map_.width || gy >= map_.height) {
            continue;
        }
        if (map_.cells[static_cast<size_t>(gy) * map_.width + gx] >= 100) {
            ++hits;
        }
    }
    return static_cast<double>(hits) / static_cast<double>(scan_xy.size());
}

common::Status MapMatcher::Match(
    const Pose2DState& initial_pose,
    const std::vector<std::pair<double, double>>& scan_xy, MatchResult* result,
    double search_xy_m, double search_yaw_rad) const {
    if (!ok_) {
        return common::Status::Error("map matcher not initialized");
    }
    if (result == nullptr || scan_xy.empty() || map_.cells.empty()) {
        return common::Status::Error("missing map, scan, or result");
    }
    const double step_xy = map_.resolution_m;
    const double step_yaw = 0.05;
    const int n_xy =
        std::max(0, static_cast<int>(std::round(search_xy_m / step_xy)));
    const int n_yaw =
        std::max(0, static_cast<int>(std::round(search_yaw_rad / step_yaw)));

    MatchResult best;
    best.refined_pose = initial_pose;
    best.score = ScorePose(initial_pose.x, initial_pose.y, initial_pose.yaw,
                           scan_xy);

    for (int iy = -n_yaw; iy <= n_yaw; ++iy) {
        const double cyaw = initial_pose.yaw + iy * step_yaw;
        for (int dx = -n_xy; dx <= n_xy; ++dx) {
            const double cx = initial_pose.x + dx * step_xy;
            for (int dy = -n_xy; dy <= n_xy; ++dy) {
                const double cy = initial_pose.y + dy * step_xy;
                const double sc = ScorePose(cx, cy, cyaw, scan_xy);
                if (sc > best.score) {
                    best.score = sc;
                    best.refined_pose.x = cx;
                    best.refined_pose.y = cy;
                    best.refined_pose.yaw = cyaw;
                }
            }
        }
    }
    best.converged = best.score >= 0.5;
    *result = best;
    return common::Status::OK();
}

}  // namespace robot
}  // namespace autoloop
