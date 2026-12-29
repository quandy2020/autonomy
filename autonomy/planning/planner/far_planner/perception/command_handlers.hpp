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
 * @file command_handlers.hpp
 * @brief Callbacks for graph control commands.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_COMMAND_HANDLERS_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_COMMAND_HANDLERS_HPP_

#include <functional>

#include <automsgs/msgs/geometry_msgs/visibility_graph.pb.h>

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @struct autonomy::planning::planner::far_planner::CommandHandlers
 * @brief Callbacks invoked by CommandAdapter for each control channel.
 *
 * Fields stay public because FarRoutePlanner fills them by assignment.
 */
struct CommandHandlers {
    // Reset the live graph and map.
    std::function<void()> reset;
    // Enable graph updates when the argument is true.
    std::function<void(bool update_enabled)> update;
    // Set whether the planner may attempt a blocked goal.
    std::function<void(bool attemptable)> attemptable;
    // Import a decoded visibility graph.
    std::function<void(const automsgs::msgs::geometry_msgs::Graph&)> import_graph;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_COMMAND_HANDLERS_HPP_
