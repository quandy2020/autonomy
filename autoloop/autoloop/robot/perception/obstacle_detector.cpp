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
 * @brief L0 BFS Euclidean clustering obstacle detector (automsgs Detection2DArray).
 */

#include "robot/perception/obstacle_detector.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <string>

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
    const std::vector<automsgs::msgs::geometry_msgs::Point>& points,
    automsgs::msgs::vision_msgs::Detection2DArray* detections) const {
    if (!ok_) {
        return common::Status::Error("obstacle detector not initialized");
    }
    if (detections == nullptr) {
        return common::Status::Error("null detections output");
    }
    detections->Clear();
    detections->mutable_header()->set_frame_id("base_link");

    struct ClusterSummary {
        double cx{0.0};
        double cy{0.0};
        double radius{0.0};
        double min_dist{0.0};
        size_t pts{0};
    };
    std::vector<ClusterSummary> clusters;

    const size_t n = points.size();
    const double tol_sq = cluster_tol_m_ * cluster_tol_m_;
    std::vector<uint8_t> visited(n, 0);
    std::queue<size_t> q;

    for (size_t i = 0; i < n; ++i) {
        if (visited[i]) continue;
        if (!std::isfinite(points[i].x()) || !std::isfinite(points[i].y())) {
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
                const double dx = points[cur].x() - points[j].x();
                const double dy = points[cur].y() - points[j].y();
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
            sx += points[idx].x();
            sy += points[idx].y();
            const double d = std::hypot(points[idx].x(), points[idx].y());
            if (d < min_dist) min_dist = d;
        }
        const double cx = sx / static_cast<double>(cluster.size());
        const double cy = sy / static_cast<double>(cluster.size());
        double max_r = 0.0;
        for (size_t idx : cluster) {
            const double r =
                std::hypot(points[idx].x() - cx, points[idx].y() - cy);
            if (r > max_r) max_r = r;
        }
        clusters.push_back({cx, cy, max_r, min_dist, cluster.size()});
    }

    std::sort(clusters.begin(), clusters.end(),
              [](const ClusterSummary& a, const ClusterSummary& b) {
                  return a.min_dist < b.min_dist;
              });

    for (size_t idx = 0; idx < clusters.size(); ++idx) {
        const auto& c = clusters[idx];
        auto* det = detections->add_detections();
        det->mutable_header()->set_frame_id("base_link");
        det->set_id("obs_" + std::to_string(idx));
        auto* bb = det->mutable_bbox();
        bb->mutable_center()->mutable_position()->set_x(c.cx);
        bb->mutable_center()->mutable_position()->set_y(c.cy);
        bb->set_size_x(2.0 * c.radius);
        bb->set_size_y(2.0 * c.radius);
        auto* res = det->add_results();
        res->mutable_hypothesis()->set_class_id("obstacle");
        res->mutable_hypothesis()->set_score(1.0);
        res->mutable_pose()->mutable_pose()->mutable_pose()->mutable_position()->set_x(c.cx);
        res->mutable_pose()->mutable_pose()->mutable_pose()->mutable_position()->set_y(c.cy);
    }
    return common::Status::OK();
}

}  // namespace robot
}  // namespace autoloop
