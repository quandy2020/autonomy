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
 * @file topology.hpp
 * @brief Index shared scenario-tree controls by semantic action history to
 *        preserve nonanticipativity.
 */

#pragma once

#include "autonomy/planning/behavior/prediction.hpp"

namespace autonomy::planning::behavior::detail {

/**
 * @class autonomy::planning::behavior::detail::TreeTopology
 * @brief Policy trie mapping each (step, branch) pair to the lowest scenario
 *        index sharing identical prior controls.
 */
class TreeTopology final
{
public:
    /**
     * @brief Construct the scenario-tree ownership table once for all line
     *        searches.
     * @param[in] tree Feasible discrete decision tree.
     * @param[in] steps Planning horizon length in discrete steps.
     */
    TreeTopology(const Decision& tree, int steps);

    /**
     * @brief Return the representative branch index owning control (@p step,
     *        @p branch).
     * @param[in] step Zero-based discrete time step.
     * @param[in] branch Zero-based scenario branch index.
     * @return Lowest branch index in the same nonanticipativity equivalence
     *         class.
     */
    int Owner(int step, int branch) const;

private:
    int count_;
    std::vector<int> owners_;
};

}  // namespace autonomy::planning::behavior::detail
