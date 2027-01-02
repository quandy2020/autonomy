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
 * @file rollout.hpp
 * @brief EPSILON single-switch DCP-Tree policy expansion with prefix reuse.
 */

#pragma once

#include <limits>

#include "autonomy/planning/behavior/model/decision_types.hpp"
#include "autonomy/planning/behavior/prediction.hpp"

namespace autonomy::planning::behavior::detail {

/**
 * @class autonomy::planning::behavior::detail::Rollout
 * @brief Expand all feasible single-switch semantic policies under one root.
 */
class Rollout final
{
public:
    /** @brief Infinite loss sentinel excluding a trajectory from a scenario. */
    static constexpr double kBlocked = std::numeric_limits<double>::infinity();

    /** @brief Semantic actions in deterministic tie-breaking order. */
    static constexpr Action kActions[] = {Action::kFollow, Action::kYield,
                                          Action::kLeft, Action::kRight,
                                          Action::kBrake};

    /**
     * @brief Bind immutable planning inputs for one root evaluation.
     * @param[in] request Synchronized robot state, goal, and ongoing action.
     * @param[in] options Resolved motion and horizon options.
     * @param[in] scenes Root-conditioned dynamic obstacle scenarios.
     * @param[in] is_free Optional static swept-disc occupancy predicate.
     */
    Rollout(const Request& request, const Options& options,
            const std::vector<Scenario>& scenes, const MapCheck& is_free);

    /**
     * @brief Expand all single-switch scripts for @p first while reusing
     *        validated prefix rollouts.
     * @param[in] first Committed semantic action on step 0.
     * @param[in,out] scripts Pre-sized scratch buffer of candidate scripts.
     * @return Index of the verified emergency-braking fallback script, or
     *         @c scripts.size() when full-stop safety fails.
     */
    std::size_t Expand(Action first, std::vector<Script>& scripts) const;

    /**
     * @brief Integrate one nominal semantic control step for rollout and
     *        guided-branching threat screening.
     * @param[in] s Current robot kinematic state.
     * @param[out] out Next robot kinematic state.
     * @param[in] action Active semantic action.
     * @param[in] goal Local navigation target (m).
     * @param[in] o Resolved motion limits.
     */
    static void Advance(const State& s, State& out, Action action,
                        const Point& goal, const Options& o);

private:
    bool Append(Script& script, Action action, double& effort) const;
    void Complete(Script& out, const Script& prefix, Action next,
                  double effort) const;

    const Request& request_;
    const Options& options_;
    const std::vector<Scenario>& scenes_;
    const MapCheck& is_free_;
};

}  // namespace autonomy::planning::behavior::detail
