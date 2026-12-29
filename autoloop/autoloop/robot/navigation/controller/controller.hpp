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
 * @file controller.hpp
 * @brief L0 unified local controller switching between Pure Pursuit and obstacle-aware MPC.
 */

#include <utility>
#include <vector>

#include "common/base/status.hpp"
#include "robot/navigation/controller/mpc_controller.hpp"
#include "robot/navigation/controller/pure_pursuit_controller.hpp"

namespace autoloop {
namespace robot {

class Controller {
public:
    common::Status Init();

    /**
     * @brief Compute velocity command: uses MPC when obstacles are present, else Pure Pursuit.
     */
    common::Status Compute(
        const ControlPose2D& pose,
        const std::vector<std::pair<double, double>>& path_xy,
        const std::vector<std::pair<double, double>>& obstacles_xy,
        ControlCmd* cmd) const;

    bool ok() const { return ok_; }

private:
    PurePursuitController pp_;
    MpcController mpc_;
    bool ok_{false};
};

}  // namespace robot
}  // namespace autoloop
