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
 * @brief L0 unified local controller dispatcher (automsgs native).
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
    const automsgs::msgs::geometry_msgs::Pose2D& pose,
    const automsgs::msgs::nav_msgs::Path& path,
    const std::vector<automsgs::msgs::geometry_msgs::Point>& obstacles,
    automsgs::msgs::geometry_msgs::Twist* cmd) const {
    if (!ok_) {
        return common::Status::Error("controller not initialized");
    }
    if (cmd == nullptr || path.poses_size() == 0) {
        return common::Status::Error("empty path or null cmd");
    }
    if (!obstacles.empty()) {
        const auto& goal = path.poses(path.poses_size() - 1).pose().position();
        return mpc_.ComputeCommand(pose, goal, obstacles, cmd);
    }
    return pp_.ComputeCommand(pose, path, cmd);
}

}  // namespace robot
}  // namespace autoloop
