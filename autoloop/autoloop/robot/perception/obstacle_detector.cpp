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
 * @file obstacle_detector.cpp
 * @brief L0 BFS Euclidean clustering obstacle detector.
 */

#include "robot/perception/obstacle_detector.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace autoloop {
namespace robot {

common::Status ObstacleDetector::Init() { return Init(0.35, 3); }

common::Status ObstacleDetector::Init(double cluster_tol_m,
                                      size_t min_cluster_pts) {
    if (!std::isfinite(cluster_tol_m) || cluster_tol_m <= 0.0 ||
        min_cluster_pts == 0) {
        return common::Status::Error("invalid obstacle detector config");
    }
    cluster_tol_m_ = cluster_tol_m;
    min_cluster_pts_ = min_cluster_pts;
    ok_ = true;
    return common::Status::OK();
}

common::Status ObstacleDetector::Detect(
    const std::vector<std::pair<double, double>>& points_xy,
    std::vector<DetectedObstacle>* obstacles) const {
    if (!ok_) {
        return common::Status::Error("obstacle detector not initialized");
    }
    if (obstacles == nullptr) {
        return common::Status::Error("null obstacles output");
    }
    obstacles->clear();
    const size_t n = points_xy.size();
    const double tol_sq = cluster_tol_m_ * cluster_tol_m_;
    std::vector<uint8_t> visited(n, 0);
    std::queue<size_t> q;

    for (size_t i = 0; i < n; ++i) {
        if (visited[i]) continue;
        if (!std::isfinite(points_xy[i].first) ||
            !std::isfinite(points_xy[i].second)) {
            visited[i] = 1;
            continue;
        }
        std::vector<size_t> cluster;
        visited[i] = 1;
        q.push(i);
        while (!q.empty()) {
            const size_t cur = q.front();
            q.pop();
            cluster.push_back(cur);
            for (size_t j = 0; j < n; ++j) {
                if (visited[j]) continue;
                const double dx = points_xy[cur].first - points_xy[j].first;
                const double dy = points_xy[cur].second - points_xy[j].second;
                if (dx * dx + dy * dy <= tol_sq) {
                    visited[j] = 1;
                    q.push(j);
                }
            }
        }
        if (cluster.size() < min_cluster_pts_) {
            continue;
        }
        double sx = 0.0, sy = 0.0;
        double min_dist = std::numeric_limits<double>::infinity();
        for (size_t idx : cluster) {
            sx += points_xy[idx].first;
            sy += points_xy[idx].second;
            const double d =
                std::hypot(points_xy[idx].first, points_xy[idx].second);
            if (d < min_dist) min_dist = d;
        }
        const double cx = sx / static_cast<double>(cluster.size());
        const double cy = sy / static_cast<double>(cluster.size());
        double max_r = 0.0;
        for (size_t idx : cluster) {
            const double r =
                std::hypot(points_xy[idx].first - cx, points_xy[idx].second - cy);
            if (r > max_r) max_r = r;
        }
        obstacles->push_back({cx, cy, max_r, min_dist, cluster.size()});
    }
    std::sort(obstacles->begin(), obstacles->end(),
              [](const DetectedObstacle& a, const DetectedObstacle& b) {
                  return a.min_dist_m < b.min_dist_m;
              });
    return common::Status::OK();
}

}  // namespace robot
}  // namespace autoloop
