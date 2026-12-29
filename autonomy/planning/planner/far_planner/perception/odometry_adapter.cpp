/*
 * Copyright 2026 The Openbot Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @file odometry_adapter.cpp
 * @brief Autolink odometry ingress (implementation).
 */

#include "autonomy/planning/planner/far_planner/perception/odometry_adapter.hpp"

#include <cmath>

#include <autolink/node/node.hpp>

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

void OdometryAdapter::Feed(const automsgs::msgs::nav_msgs::Odometry& odom) {
    latest_ = odom;
    has_sample_ = true;
}

bool OdometryAdapter::Start(
    std::shared_ptr<autolink::Node> node, const std::string& channel,
    const std::function<void(const automsgs::msgs::nav_msgs::Odometry&)>& ingest) {
    reader_.reset();
    node_ = std::move(node);
    if (!node_ || channel.empty()) return true;
    if (!ingest) return false;
    auto reader = node_->CreateReader<automsgs::msgs::nav_msgs::Odometry>(
        channel, [ingest](const std::shared_ptr<automsgs::msgs::nav_msgs::Odometry>& msg) {
            if (!msg) return;
            const auto& pose = msg->pose().pose().pose();
            const auto& orientation = pose.orientation();
            const double norm = orientation.x() * orientation.x() + orientation.y() * orientation.y() +
                                orientation.z() * orientation.z() + orientation.w() * orientation.w();
            if (!std::isfinite(pose.position().x()) || !std::isfinite(pose.position().y()) ||
                !std::isfinite(pose.position().z()) || !std::isfinite(norm) || norm <= 1e-12) {
                return;
            }
            ingest(*msg);
        });
    if (!reader) return false;
    reader_ = reader;
    return true;
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
