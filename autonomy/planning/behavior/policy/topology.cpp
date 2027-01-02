/*
 * Copyright 2025 The Openbot Authors (duyongquan)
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
 * @file topology.cpp
 * @brief Index shared controls by semantic history, preserving nonanticipativity (implementation).
 */
#include "autonomy/planning/behavior/policy/topology.hpp"

#include <array>
namespace autonomy::planning::behavior::detail {
TreeTopology::TreeTopology(const Decision& tree, int steps)
    : count_(static_cast<int>(tree.branches.size())), owners_(steps * count_) {
    // A single-switch policy can only split the still-unswitched group.
    for (int i = tree.shared_steps; i < steps; ++i) {
        std::array<int, 5> first;
        first.fill(-1);
        for (int j = 0; j < count_; ++j) {
            const auto& b = tree.branches[j];
            if (i > b.switch_step) {
                owners_[i * count_ + j] = Owner(i - 1, j);
                continue;
            }
            const Action action = i == b.switch_step ? b.next : tree.action;
            int& representative = first.at(static_cast<int>(action));
            if (representative < 0)
                representative = j;
            owners_[i * count_ + j] = representative;
        }
    }
}
int TreeTopology::Owner(int step, int branch) const {
    return owners_[step * count_ + branch];
}

}  // namespace autonomy::planning::behavior::detail
