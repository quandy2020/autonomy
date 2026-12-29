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
 * @file command_adapter.cpp
 * @brief Autolink graph control command ingress (implementation).
 */

#include "autonomy/planning/planner/far_planner/perception/command_adapter.hpp"

#include <autolink/node/node.hpp>
#include <automsgs/msgs/std_msgs/bool.pb.h>
#include <automsgs/msgs/std_msgs/empty.pb.h>

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

bool CommandAdapter::Start(std::shared_ptr<autolink::Node> node, const CommandOptions& options,
                              CommandHandlers handlers) {
    readers_.clear();
    node_ = std::move(node);
    if (!node_) return true;
    auto keep = [&](auto reader) {
        if (!reader) return false;
        readers_.push_back(std::move(reader));
        return true;
    };
    if (!options.reset_graph_channel.empty()) {
        if (!handlers.reset) return false;
        if (!keep(node_->CreateReader<automsgs::msgs::std_msgs::Empty>(
                options.reset_graph_channel,
                [reset = handlers.reset](const std::shared_ptr<automsgs::msgs::std_msgs::Empty>& msg) {
                    if (msg) reset();
                }))) {
            return false;
        }
    }
    if (!options.update_graph_channel.empty()) {
        if (!handlers.update) return false;
        if (!keep(node_->CreateReader<automsgs::msgs::std_msgs::Bool>(
                options.update_graph_channel,
                [update = handlers.update](const std::shared_ptr<automsgs::msgs::std_msgs::Bool>& msg) {
                    if (msg) update(msg->data());
                }))) {
            return false;
        }
    }
    if (!options.attemptable_channel.empty()) {
        if (!handlers.attemptable) return false;
        if (!keep(node_->CreateReader<automsgs::msgs::std_msgs::Bool>(
                options.attemptable_channel,
                [attemptable = handlers.attemptable](
                    const std::shared_ptr<automsgs::msgs::std_msgs::Bool>& msg) {
                    if (msg) attemptable(msg->data());
                }))) {
            return false;
        }
    }
    if (!options.decoded_graph_channel.empty()) {
        if (!handlers.import_graph) return false;
        if (!keep(node_->CreateReader<automsgs::msgs::geometry_msgs::Graph>(
                options.decoded_graph_channel,
                [import_graph = handlers.import_graph](
                    const std::shared_ptr<automsgs::msgs::geometry_msgs::Graph>& msg) {
                    if (msg) import_graph(*msg);
                }))) {
            return false;
        }
    }
    return true;
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
