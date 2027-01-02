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
 * @file pomdp.hpp
 * @brief Receding-horizon POMDP behavior planner combining EPSILON DCP-Tree
 *        and MARC risk-aware contingency optimization.
 */

#pragma once

#include <memory>

#include "autonomy/common/macros.hpp"
#include "autonomy/planning/behavior/belief/belief.hpp"
#include "autonomy/planning/behavior/model/decision_types.hpp"
#include "autonomy/planning/behavior/prediction.hpp"

namespace autonomy::common {
class ThreadPool;
}  // namespace autonomy::common

namespace autonomy::planning::behavior {

/**
 * @class autonomy::planning::behavior::PomdpPlanner
 * @brief Reusable receding-horizon behavior planner for one planning stream.
 *
 * Retains temporal belief history, per-root scratch buffers, and an optional
 * autonomy::common::ThreadPool across planning cycles.
 */
class PomdpPlanner final
{
public:
    AUTONOMY_SMART_PTR_DEFINITIONS(PomdpPlanner)

    /**
     * @brief Construct a planner with resolved mobile-base options.
     * @param[in] options Partial or full proto3 Options (omitted fields use
     *                    DefaultOptions()).
     */
    explicit PomdpPlanner(Options options = {});

    /** @brief Release worker pool and scratch storage. */
    ~PomdpPlanner();

    /** @brief Move constructor. */
    PomdpPlanner(PomdpPlanner&&) noexcept;

    /** @brief Move assignment operator. */
    PomdpPlanner& operator=(PomdpPlanner&&) noexcept;

    /**
     * @brief Select a common first step, contingency branches, and a braking
     *        fallback trajectory.
     * @param[in] request Synchronized robot state, local goal, ongoing action,
     *                    and weighted agent predictions.
     * @param[in] is_free Optional static swept-disc test; must be thread-safe
     *                    when @c parallel_roots is enabled.
     * @param[in] clearance Optional static distance/gradient query for
     *                      repulsive wall gradients during tree-iLQR.
     * @return Feasible contingency Decision on success, or an empty Decision
     *         with kInvalidInput / kInfeasible status.
     * @note Replan every @c dt from fresh measurements; branch suffixes assume
     *       the scenario is resolved by @c shared_steps and must not be
     *       executed blindly.
     */
    Decision Plan(const Request& request, const MapCheck& is_free = {},
                  const ClearanceCheck& clearance = {});

    /** @brief Clear temporal belief history when the planning frame changes. */
    void Reset();

private:
    Decision EvaluateRoot(Action first, const Request& request,
                          const MapCheck& is_free,
                          const ClearanceCheck& clearance,
                          std::vector<detail::Script>& scripts) const;

    detail::BeliefFilter beliefs_;
    Options options_;
    std::vector<std::vector<detail::Script>> workspaces_;
    std::vector<Decision> candidates_;
    std::vector<Scenario> scenes_;
    std::unique_ptr<autonomy::common::ThreadPool> pool_;
};

}  // namespace autonomy::planning::behavior
