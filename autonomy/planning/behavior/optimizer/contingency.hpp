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
 * @file contingency.hpp
 * @brief MARC bi-level CVaR and adaptive-LM tree-iLQR trajectory optimization.
 */

#pragma once

#include "autonomy/planning/behavior/model/scene.hpp"
#include "autonomy/planning/behavior/optimizer/riccati.hpp"

namespace autonomy::planning::behavior::detail {

/**
 * @class autonomy::planning::behavior::detail::ContingencyOptimizer
 * @brief Refine a feasible contingency tree without modifying the committed
 *        first control step.
 */
class ContingencyOptimizer final
{
public:
    /**
     * @brief Bind immutable cycle inputs and borrow the current root's scenes.
     * @param[in] request Current robot state, local goal, and ongoing action.
     * @param[in] options Resolved motion limits, CVaR alpha, and refinement
     *                    iterations.
     * @param[in] scenes Root-conditioned dynamic obstacle scenarios.
     * @param[in] is_free Optional static swept-disc occupancy predicate.
     * @param[in] clearance Optional static clearance/gradient callback for
     *                      repulsive wall gradients in the backward pass.
     */
    ContingencyOptimizer(const Request& request, const Options& options,
                         const std::vector<Scenario>& scenes,
                         const MapCheck& is_free,
                         const ClearanceCheck& clearance = {});

    /**
     * @brief Alternate exact CVaR tail reweighting and adaptive-LM tree iLQR.
     * @param[in,out] tree Feasible discrete decision tree refined in place.
     */
    void Refine(Decision& tree);

private:
    static void Apply(const State& a, const State& b, const Gain& gain,
                      double scale, const Options& o, const State& current,
                      State& out);
    bool Forward(const TreeTopology& topology, const Decision& tree,
                 const std::vector<Gain>& gains, double scale);

    const Request& request_;
    const Options& options_;
    const std::vector<Scenario>& scenes_;
    const MapCheck& is_free_;
    const ClearanceCheck& clearance_;
    Decision trial_;
    std::vector<Gain> gains_;
    RiccatiWorkspace riccati_ws_;
};

}  // namespace autonomy::planning::behavior::detail
