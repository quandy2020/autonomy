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
 * @file tracker.hpp
 * @brief L0 multi-object constant-velocity tracker operating natively on
 *        automsgs::msgs::vision_msgs::Detection2DArray.
 */

#include <cstdint>
#include <vector>

#include "automsgs/msgs/vision_msgs/detection2d_array.pb.h"
#include "common/base/status.hpp"

namespace autoloop {
namespace robot {

struct TrackedObject {
    uint64_t id{0};
    double x{0.0};
    double y{0.0};
    double vx{0.0};
    double vy{0.0};
    double radius_m{0.0};
    uint32_t hits{0};
    uint32_t missed{0};
    bool confirmed{false};
};

class Tracker {
public:
    common::Status Init();
    common::Status Init(double gate_dist_m, uint32_t min_hits = 2,
                        uint32_t max_missed = 3);

    /**
     * @brief Predict tracks forward by dt_sec, associate automsgs Detection2DArray,
     *        and manage track lifecycle.
     */
    common::Status Update(
        double dt_sec,
        const automsgs::msgs::vision_msgs::Detection2DArray& detections);

    /// Export confirmed tracks as canonical automsgs Detection2DArray.
    automsgs::msgs::vision_msgs::Detection2DArray ConfirmedDetections() const;

    const std::vector<TrackedObject>& tracks() const { return tracks_; }
    bool ok() const { return ok_; }

private:
    double gate_dist_m_{0.8};
    uint32_t min_hits_{2};
    uint32_t max_missed_{3};
    uint64_t next_id_{1};
    std::vector<TrackedObject> tracks_;
    bool ok_{false};
};

}  // namespace robot
}  // namespace autoloop
