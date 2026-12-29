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
 * @file mpc_controller.hpp
 * @brief L0 receding-horizon unicycle MPC/DWA rollout controller with obstacle clearance cost.
 */

#include <utility>
#include <vector>

#include "common/base/status.hpp"
#include "robot/navigation/controller/pure_pursuit_controller.hpp"

namespace autoloop {
namespace robot {

struct MpcConfig {
    int horizon_steps{10};
    double dt_sec{0.1};
    double max_vx{1.2};
    double max_wz{1.8};
    double obstacle_clearance_m{0.35};
};

class MpcController {
public:
    common::Status Init();
    common::Status Init(const MpcConfig& cfg);

    /**
     * @brief Evaluate candidate (vx, wz) rollouts minimizing goal + obstacle + control cost.
     */
    common::Status ComputeCommand(
        const ControlPose2D& pose, std::pair<double, double> goal_xy,
        const std::vector<std::pair<double, double>>& obstacles_xy,
        ControlCmd* cmd) const;

    bool ok() const { return ok_; }

private:
    MpcConfig cfg_{};
    bool ok_{false};
};

}  // namespace robot
}  // namespace autoloop
