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
 * @file command_options.hpp
 * @brief Graph control channel options.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_COMMAND_OPTIONS_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_COMMAND_OPTIONS_HPP_

#include <string>

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @struct autonomy::planning::planner::far_planner::CommandOptions
 * @brief Autolink channels that control graph reset, update, and import.
 *
 * Fields stay public because FarPlanner fills them by assignment. An empty
 * channel disables that subscription.
 */
struct CommandOptions {
    // Channel that imports a decoded visibility graph.
    std::string decoded_graph_channel;
    // Channel that resets the graph.
    std::string reset_graph_channel;
    // Channel that enables or pauses graph updates.
    std::string update_graph_channel;
    // Channel that sets attemptable status.
    std::string attemptable_channel;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_COMMAND_OPTIONS_HPP_
