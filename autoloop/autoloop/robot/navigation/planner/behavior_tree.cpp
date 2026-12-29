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
 * @file behavior_tree.cpp
 * @brief L0 deterministic Behavior Tree tick engine.
 */

#include "robot/navigation/planner/behavior_tree.hpp"

#include <utility>

namespace autoloop {
namespace robot {

common::Status BehaviorTree::Init() {
    ok_ = true;
    return common::Status::OK();
}

void BehaviorTree::SetRoot(std::shared_ptr<BtNode> root) {
    root_ = std::move(root);
}

BtStatus BehaviorTree::Tick(std::vector<BtTransitionEvent>* transitions) {
    if (!ok_ || !root_) {
        return BtStatus::kFailure;
    }
    if (transitions != nullptr) {
        transitions->clear();
    }
    return TickNode(root_, transitions);
}

BtStatus BehaviorTree::TickNode(const std::shared_ptr<BtNode>& node,
                                std::vector<BtTransitionEvent>* transitions) {
    if (!node) {
        return BtStatus::kFailure;
    }
    BtStatus result = BtStatus::kFailure;
    if (node->kind == BtNode::Kind::kAction) {
        result = node->action ? node->action() : BtStatus::kFailure;
    } else if (node->kind == BtNode::Kind::kSequence) {
        result = BtStatus::kSuccess;
        for (const auto& child : node->children) {
            const BtStatus cs = TickNode(child, transitions);
            if (cs != BtStatus::kSuccess) {
                result = cs;
                break;
            }
        }
    } else if (node->kind == BtNode::Kind::kFallback) {
        result = BtStatus::kFailure;
        for (const auto& child : node->children) {
            const BtStatus cs = TickNode(child, transitions);
            if (cs != BtStatus::kFailure) {
                result = cs;
                break;
            }
        }
    }
    if (transitions != nullptr && result != node->last_status) {
        transitions->push_back({node->name, node->last_status, result});
    }
    node->last_status = result;
    return result;
}

}  // namespace robot
}  // namespace autoloop
