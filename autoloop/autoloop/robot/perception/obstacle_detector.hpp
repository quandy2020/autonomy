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
 * @file obstacle_detector.hpp
 * @brief L0 2D Euclidean clustering obstacle detector from LiDAR Cartesian points.
 */

#include <utility>
#include <vector>

#include "common/base/status.hpp"

namespace autoloop {
namespace robot {

struct DetectedObstacle {
    double cx{0.0};
    double cy{0.0};
    double radius_m{0.0};
    double min_dist_m{0.0};
    size_t point_count{0};
};

class ObstacleDetector {
public:
    common::Status Init();
    common::Status Init(double cluster_tol_m, size_t min_cluster_pts = 3);

    /**
     * @brief Cluster 2D points into obstacles sorted by ascending distance from robot.
     */
    common::Status Detect(
        const std::vector<std::pair<double, double>>& points_xy,
        std::vector<DetectedObstacle>* obstacles) const;

    bool ok() const { return ok_; }

private:
    double cluster_tol_m_{0.35};
    size_t min_cluster_pts_{3};
    bool ok_{false};
};

}  // namespace robot
}  // namespace autoloop
