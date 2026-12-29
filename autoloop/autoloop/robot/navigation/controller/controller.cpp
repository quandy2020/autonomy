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
 * @file controller.cpp
 * @brief L0 unified local controller dispatcher.
 */

#include "robot/navigation/controller/controller.hpp"

namespace autoloop {
namespace robot {

common::Status Controller::Init() {
    auto s1 = pp_.Init();
    if (!s1.ok()) return s1;
    auto s2 = mpc_.Init();
    if (!s2.ok()) return s2;
    ok_ = true;
    return common::Status::OK();
}

common::Status Controller::Compute(
    const ControlPose2D& pose,
    const std::vector<std::pair<double, double>>& path_xy,
    const std::vector<std::pair<double, double>>& obstacles_xy,
    ControlCmd* cmd) const {
    if (!ok_) {
        return common::Status::Error("controller not initialized");
    }
    if (cmd == nullptr || path_xy.empty()) {
        return common::Status::Error("empty path or null cmd");
    }
    if (!obstacles_xy.empty()) {
        return mpc_.ComputeCommand(pose, path_xy.back(), obstacles_xy, cmd);
    }
    return pp_.ComputeCommand(pose, path_xy, cmd);
}

}  // namespace robot
}  // namespace autoloop
