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

#pragma once

/**
 * @file behavior_tree.hpp
 * @brief L0 deterministic Behavior Tree engine emitting node transition logs for L1/L6 attribution.
 */

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "common/base/status.hpp"

namespace autoloop {
namespace robot {

enum class BtStatus : int {
    kIdle = 0,
    kRunning = 1,
    kSuccess = 2,
    kFailure = 3,
};

struct BtTransitionEvent {
    std::string node_name;
    BtStatus previous{BtStatus::kIdle};
    BtStatus current{BtStatus::kIdle};
};

struct BtNode {
    enum class Kind { kSequence, kFallback, kAction };
    std::string name;
    Kind kind{Kind::kAction};
    std::function<BtStatus()> action;
    std::vector<std::shared_ptr<BtNode>> children;
    BtStatus last_status{BtStatus::kIdle};
};

class BehaviorTree {
public:
    common::Status Init();
    void SetRoot(std::shared_ptr<BtNode> root);

    /**
     * @brief Tick tree once and record every node status transition for L1 evidence logging.
     */
    BtStatus Tick(std::vector<BtTransitionEvent>* transitions = nullptr);

    bool ok() const { return ok_; }

private:
    BtStatus TickNode(const std::shared_ptr<BtNode>& node,
                      std::vector<BtTransitionEvent>* transitions);

    std::shared_ptr<BtNode> root_;
    bool ok_{false};
};

}  // namespace robot
}  // namespace autoloop
