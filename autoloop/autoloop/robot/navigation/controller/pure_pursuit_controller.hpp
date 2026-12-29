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
 * @file pure_pursuit_controller.hpp
 * @brief L0 geometric Pure Pursuit path-tracking controller with curvature speed regulation.
 */

#include <utility>
#include <vector>

#include "common/base/status.hpp"

namespace autoloop {
namespace robot {

struct ControlPose2D {
    double x{0.0};
    double y{0.0};
    double yaw{0.0};
};

struct ControlCmd {
    double vx{0.0};
    double wz{0.0};
};

struct PurePursuitConfig {
    double lookahead_m{0.6};
    double target_speed_mps{0.8};
    double max_angular_rps{1.8};
    double goal_tolerance_m{0.15};
};

class PurePursuitController {
public:
    common::Status Init();
    common::Status Init(const PurePursuitConfig& cfg);

    /**
     * @brief Compute (vx, wz) to track path from pose; outputs zero twist inside goal_tolerance.
     */
    common::Status ComputeCommand(
        const ControlPose2D& pose,
        const std::vector<std::pair<double, double>>& path_xy,
        ControlCmd* cmd) const;

    bool ok() const { return ok_; }

private:
    PurePursuitConfig cfg_{};
    bool ok_{false};
};

}  // namespace robot
}  // namespace autoloop
