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
 * @file cvar.hpp
 * @brief Exact finite-support Conditional Value-at-Risk (CVaR) linear program.
 */

#pragma once

#include "autonomy/planning/behavior/model/scene.hpp"

namespace autonomy::planning::behavior::detail {

/**
 * @class autonomy::planning::behavior::detail::Cvar
 * @brief Solve the MARC discrete tail-risk dual linear program.
 */
class Cvar final
{
public:
    /**
     * @brief Maximize weighted loss subject to 0 <= q_i <= p_i/(1-alpha) and
     *        sum(q_i) = 1.
     * @param[in] tree Feasible contingency tree with branch probabilities and
     *                 total costs.
     * @param[in] alpha Confidence level in [0, 1); tail probability mass is
     *                  1 - alpha.
     * @return Tail weights in scenario order (fractional atoms supported).
     */
    static std::vector<double> TailWeights(const Decision& tree, double alpha);

    /**
     * @brief Fill tail weights into a caller-owned buffer to avoid repeated
     *        allocations.
     * @param[in] tree Feasible contingency tree.
     * @param[in] alpha Confidence level in [0, 1).
     * @param[out] weights Output buffer resized to @c tree.branches.size().
     */
    static void TailWeights(const Decision& tree, double alpha,
                            std::vector<double>& weights);

    /**
     * @brief Evaluate the CVaR tail risk of a complete feasible tree.
     * @param[in] tree Feasible contingency tree.
     * @param[in] alpha Confidence level in [0, 1).
     * @return Probability-weighted tail expected cost.
     */
    static double TailCost(const Decision& tree, double alpha);

private:
    Cvar() = delete;
};

}  // namespace autonomy::planning::behavior::detail
