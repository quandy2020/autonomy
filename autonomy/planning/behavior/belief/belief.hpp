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
 * @file belief.hpp
 * @brief Cross-cycle Bayesian intent belief filter from time-aligned agent
 *        observations.
 */

#pragma once

#include <unordered_map>

#include "autonomy/planning/behavior/prediction.hpp"

namespace autonomy::planning::behavior::detail {

/**
 * @class autonomy::planning::behavior::detail::BeliefFilter
 * @brief One-cycle track history maintaining normalized per-agent mode beliefs.
 *
 * Agent IDs must be unique positive integers and mode ordering must remain
 * stable across consecutive cycles.
 */
class BeliefFilter final
{
public:
    /**
     * @brief Update mode weights once per monotonic timestamp from position
     *        prediction residuals.
     * @param[in,out] snapshot Planning request whose prediction weights are
     *                         updated in place.
     * @param[in] sigma Position observation standard deviation (m).
     * @param[in] horizon Maximum time gap (s) before prior history expires.
     * @return True when timestamps and track IDs are valid; false on invalid
     *         or out-of-order observations.
     */
    bool Update(Request& snapshot, double sigma, double horizon);

    /** @brief Discard stored track history when changing frames or clocks. */
    void Reset();

private:
    double last_time_ = 0;
    std::unordered_map<int, AgentModes> history_;
};

}  // namespace autonomy::planning::behavior::detail
