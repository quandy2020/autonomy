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
 * @file boundary_publisher.cpp
 * @brief Autolink local navigation-boundary publisher (implementation).
 */

#include "autonomy/planning/planner/far_planner/perception/boundary_publisher.hpp"

#include <autolink/node/node.hpp>
#include <autolink/node/writer.hpp>

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

BoundaryPublisher::BoundaryPublisher(std::shared_ptr<autolink::Node> node,
                                     const std::string& channel)
    : node_(std::move(node)) {
    if (!node_ || channel.empty()) return;
    writer_ = node_->CreateWriter<automsgs::msgs::geometry_msgs::PolygonStamped>(channel);
}

void BoundaryPublisher::Publish(const std::vector<std::pair<Point3D, Point3D>>& boundary,
                                const std::string& frame_id, float z) {
    if (!writer_ || boundary.empty()) return;
    automsgs::msgs::geometry_msgs::PolygonStamped message;
    message.mutable_header()->set_frame_id(frame_id);
    float index_z = z;
    for (const auto& edge : boundary) {
        auto* first = message.mutable_polygon()->add_points();
        first->set_x(edge.first.x());
        first->set_y(edge.first.y());
        first->set_z(index_z);
        auto* second = message.mutable_polygon()->add_points();
        second->set_x(edge.second.x());
        second->set_y(edge.second.y());
        second->set_z(index_z);
        index_z += 0.001f;
    }
    auto typed = std::static_pointer_cast<
        autolink::Writer<automsgs::msgs::geometry_msgs::PolygonStamped>>(writer_);
    if (typed) typed->Write(message);
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
