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
 * @file command_adapter.hpp
 * @brief Autolink graph control command ingress.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_COMMAND_ADAPTER_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_COMMAND_ADAPTER_HPP_

#include <memory>
#include <vector>

#include <autolink/node/node.hpp>

#include "autonomy/planning/planner/far_planner/perception/command_handlers.hpp"
#include "autonomy/planning/planner/far_planner/perception/command_options.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::CommandAdapter
 * @brief Subscribes to graph reset, update, attemptable, and import channels.
 */
class CommandAdapter {
public:
    /**
     * @brief Subscribe to every non-empty command channel.
     *
     * A null node is treated as success. A configured channel requires the
     * matching handler. The node is owned by PlannerServer and only borrowed here.
     *
     * @param[in] node PlannerServer Autolink node, or null.
     * @param[in] options Command channel names.
     * @param[in] handlers Callbacks invoked for each command.
     * @return false when a required reader or handler is missing.
     */
    bool Start(std::shared_ptr<autolink::Node> node, const CommandOptions& options,
               CommandHandlers handlers);

private:
    std::shared_ptr<autolink::Node> node_;
    std::vector<std::shared_ptr<void>> readers_;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_COMMAND_ADAPTER_HPP_
