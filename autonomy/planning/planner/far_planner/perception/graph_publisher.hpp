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
 * @file graph_publisher.hpp
 * @brief Autolink visibility-graph publisher.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_GRAPH_PUBLISHER_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_GRAPH_PUBLISHER_HPP_

#include <memory>
#include <string>

#include <autolink/node/node.hpp>
#include <automsgs/msgs/geometry_msgs/visibility_graph.pb.h>

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::GraphPublisher
 * @brief Publishes the encoded visibility graph on an Autolink channel.
 */
class GraphPublisher {
public:
    /**
     * @brief Construct an idle publisher; Publish() is a no-op until a writer exists.
     */
    GraphPublisher() = default;

    /**
     * @brief Create a writer for the graph channel.
     *
     * A null node or empty channel leaves Publish() as a no-op. Writer creation
     * failure also leaves the publisher idle; HasWriter() reports that case.
     * The node is owned by PlannerServer and only borrowed here.
     *
     * @param[in] node PlannerServer Autolink node, or null.
     * @param[in] channel Graph channel name.
     */
    GraphPublisher(std::shared_ptr<autolink::Node> node, const std::string& channel);

    /**
     * @brief True when a writer was created for a non-empty channel.
     * @return true when Publish() can write to Autolink.
     */
    bool HasWriter() const { return writer_ != nullptr; }

    /**
     * @brief Publish a non-empty visibility graph.
     *
     * Empty graphs are ignored so subscribers do not receive a reset snapshot.
     *
     * @param[in] graph Encoded visibility graph.
     */
    void Publish(const automsgs::msgs::geometry_msgs::Graph& graph);

private:
    std::shared_ptr<autolink::Node> node_;
    std::shared_ptr<void> writer_;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_GRAPH_PUBLISHER_HPP_
