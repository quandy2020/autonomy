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
 * @file branching.hpp
 * @brief Policy-conditioned intention branching with reachable occupancy
 *        unions.
 */

#pragma once

#include "autonomy/planning/behavior/prediction.hpp"

namespace autonomy::planning::behavior::detail {

/**
 * @class autonomy::planning::behavior::detail::GuidedBranching
 * @brief Expand the most imminent dynamic conflicts within a bounded scenario
 *        budget while preserving reachable mode unions for unexpanded agents.
 */
class GuidedBranching final
{
public:
    /**
     * @brief Bind an immutable request snapshot for the current planning cycle.
     * @param[in] request Current planning request.
     * @param[in] options Resolved planning options.
     */
    GuidedBranching(const Request& request, const Options& options);

    /**
     * @brief Reject mixed joint/independent predictions or invalid mode fields.
     * @return True when prediction inputs and @c max_scenarios are valid.
     */
    bool Validate() const;

    /**
     * @brief Generate the root-specific joint scenario distribution and
     *        reachable occupancy unions.
     * @param[in] root Semantic root action used to screen conflict times.
     * @param[out] scenes Output expanded scenario list.
     */
    void Build(Action root, std::vector<Scenario>& scenes);

    /**
     * @brief Attach expanded mode indices (-1 for union) to each branch in
     *        original agent input order.
     * @param[in,out] tree Decision tree whose branches are labeled in place.
     */
    void Label(Decision& tree) const;

private:
    const Request& request_;
    const Options& options_;
    std::vector<std::vector<int>> indices_;
};

}  // namespace autonomy::planning::behavior::detail
