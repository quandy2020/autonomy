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
 * @brief L0 2D Euclidean clustering obstacle detector operating natively on
 *        automsgs geometry_msgs::Point and vision_msgs::Detection2DArray.
 */

#include <cstddef>
#include <vector>

#include "automsgs/msgs/geometry_msgs/point.pb.h"
#include "automsgs/msgs/vision_msgs/detection2d_array.pb.h"
#include "common/base/status.hpp"

namespace autoloop {
namespace robot {

class ObstacleDetector {
public:
    common::Status Init();
    common::Status Init(double cluster_tol_m, size_t min_cluster_pts = 3);

    /**
     * @brief Cluster automsgs 2D points into automsgs Detection2DArray sorted by
     *        ascending distance from robot origin.
     */
    common::Status Detect(
        const std::vector<automsgs::msgs::geometry_msgs::Point>& points,
        automsgs::msgs::vision_msgs::Detection2DArray* detections) const;

    bool ok() const { return ok_; }

private:
    double cluster_tol_m_{0.35};
    size_t min_cluster_pts_{3};
    bool ok_{false};
};

}  // namespace robot
}  // namespace autoloop
