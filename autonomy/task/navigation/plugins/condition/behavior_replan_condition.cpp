/*
 * Copyright 2026 The Openbot Authors (duyongquan)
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
 * @file behavior_replan_condition.cpp
 * @brief BehaviorTree condition node reporting whether persistent behavior
 *        blockage requires an immediate global replan.
 */

#include "autonomy/task/behavior_tree/plugins/bt_node_base.hpp"

namespace autonomy::task::plugins::navigation {

/**
 * @class autonomy::task::plugins::navigation::BehaviorReplanCondition
 * @brief Succeeds when @c needs_replan is true on the Blackboard.
 */
class BehaviorReplanCondition : public BtCondition
{
public:
    BehaviorReplanCondition(const std::string& name,
                            const BT::NodeConfig& config)
        : BtCondition(name, config) {}

    static BT::PortsList providedPorts()
    {
        return {
            BT::InputPort<bool>(
                "needs_replan", false,
                "Set true by BehaviorDecide when blockage persists"),
        };
    }

protected:
    BT::NodeStatus OnEvaluate() override
    {
        bool needs_replan = false;
        getInput("needs_replan", needs_replan);
        return needs_replan ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }
};

}  // namespace autonomy::task::plugins::navigation

BT_REGISTER_NODES(factory)
{
    factory.registerNodeType<
        autonomy::task::plugins::navigation::BehaviorReplanCondition>(
        "BehaviorReplanRequired");
}
