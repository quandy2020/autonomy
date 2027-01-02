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
 * @file decision_types.hpp
 * @brief Internal rollout candidate structure and physical input validator.
 */

#pragma once

#include "autonomy/planning/behavior/prediction.hpp"

namespace autonomy::planning::behavior::detail {

/**
 * @brief Internal single-switch DCP candidate with per-scenario costs.
 */
struct Script {
    Action next = kFollow;
    int change = 0;
    std::vector<State> path;
    std::vector<double> costs;
    std::vector<AgentProgress> progress;
};

/**
 * @class autonomy::planning::behavior::detail::InputValidator
 * @brief Validate robot state and physical planning limits before rollout.
 */
class InputValidator final
{
public:
    /**
     * @brief Check initial state and motion limits, ensuring sufficient horizon
     *        to brake to a full stop after step one.
     * @param[in] request Synchronized single-cycle planning request.
     * @param[in] options Resolved mobile-base options.
     * @return True when all scalar bounds and state fields are valid.
     * @note Scene weights and agent fields are validated during Scene::Prepare
     *       and GuidedBranching::Validate.
     */
    static bool ValidInput(const Request& request, const Options& options);

private:
    InputValidator() = delete;
};

}  // namespace autonomy::planning::behavior::detail
