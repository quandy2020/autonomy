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
 * @file graph_publisher.cpp
 * @brief Autolink visibility-graph publisher (implementation).
 */

#include "autonomy/planning/planner/far_planner/perception/graph_publisher.hpp"

#include <autolink/node/node.hpp>
#include <autolink/node/writer.hpp>

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

GraphPublisher::GraphPublisher(std::shared_ptr<autolink::Node> node, const std::string& channel)
    : node_(std::move(node)) {
    if (!node_ || channel.empty()) return;
    writer_ = node_->CreateWriter<automsgs::msgs::geometry_msgs::Graph>(channel);
}

void GraphPublisher::Publish(const automsgs::msgs::geometry_msgs::Graph& graph) {
    if (!writer_ || graph.nodes_size() == 0) return;
    auto typed = std::static_pointer_cast<
        autolink::Writer<automsgs::msgs::geometry_msgs::Graph>>(writer_);
    if (typed) typed->Write(graph);
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
