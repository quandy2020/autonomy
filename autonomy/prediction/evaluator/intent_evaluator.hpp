/*
 * Copyright 2026 The Openbot Authors (duyongquan)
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
 * @file intent_evaluator.hpp
 * @brief Context-aware multi-modal intent probability evaluator producing
 *        stable-order priors for behavior::BeliefFilter.
 */

#pragma once

#include "autonomy/prediction/common/prediction_types.hpp"

namespace autonomy::prediction::evaluator {

/**
 * @class autonomy::prediction::evaluator::IntentEvaluator
 * @brief Score candidate agent intents ([Nominal, Left, Right, Yield]) with
 *        strictly positive normalized probabilities in fixed index order.
 */
class IntentEvaluator final
{
public:
    /**
     * @brief Evaluate multi-modal intent prior weights for one tracked agent.
     * @param[in] track Filtered dynamic agent state.
     * @param[in] ego_x Ego robot X coordinate in the planning frame (m).
     * @param[in] ego_y Ego robot Y coordinate in the planning frame (m).
     * @param[in] options Resolved PredictionOptions.
     * @param[in] is_free Optional static occupancy predicate used to attenuate
     *                    modes that lead directly into static obstacles.
     * @return Normalized IntentDistribution (1 or 2 modes if stationary, 4 if
     *         moving).
     */
    static IntentDistribution Evaluate(const TrackState& track, double ego_x,
                                       double ego_y,
                                       const proto::PredictionOptions& options,
                                       const FreeCheck& is_free = {});

private:
    IntentEvaluator() = delete;
};

}  // namespace autonomy::prediction::evaluator
