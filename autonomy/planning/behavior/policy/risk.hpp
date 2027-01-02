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
 * @file risk.hpp
 * @brief Select compatible scenario continuations under MARC CVaR tail risk.
 */

#pragma once

#include "autonomy/planning/behavior/policy/rollout.hpp"

namespace autonomy::planning::behavior::detail {

/**
 * @class autonomy::planning::behavior::detail::PolicySelector
 * @brief Determine branching time and assemble the minimum-CVaR feasible tree
 *        for one semantic root.
 */
class PolicySelector final
{
public:
    /**
     * @brief Construct the feasible contingency tree for a single DCP root.
     * @param[in] first Semantic root action committed on step 0.
     * @param[in] options Resolved motion limits, divergence threshold, and
     *                    CVaR confidence level.
     * @param[in] scenes Normalized scenario list for this root.
     * @param[in] scripts Expanded single-switch DCP candidates.
     * @param[in] stop Index of the verified emergency-braking script.
     * @param[out] result Output contingency Decision populated on success.
     */
    static void Evaluate(Action first, const Options& options,
                         const std::vector<Scenario>& scenes,
                         const std::vector<Script>& scripts, std::size_t stop,
                         Decision& result);

private:
    PolicySelector() = delete;
    static std::vector<const Script*> Select(const std::vector<Script>& scripts,
                                             int shared, std::size_t count);
    static int BranchTime(const std::vector<const Script*>& best,
                          const Options& o);
};

}  // namespace autonomy::planning::behavior::detail
