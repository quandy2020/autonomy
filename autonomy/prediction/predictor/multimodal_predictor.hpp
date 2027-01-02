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
 * @file multimodal_predictor.hpp
 * @brief Generate multi-modal nav_msgs::Agent velocity hypotheses from
 *        filtered tracks and evaluated intent distributions.
 */

#pragma once

#include "autonomy/prediction/common/prediction_types.hpp"

namespace autonomy::prediction::predictor {

/**
 * @class autonomy::prediction::predictor::MultimodalPredictor
 * @brief Convert TrackState + IntentDistribution into AgentPrediction modes
 *        directly consumable by autonomy::planning::behavior.
 */
class MultimodalPredictor final
{
public:
    /**
     * @brief Generate multi-modal Agent hypotheses for one tracked agent.
     * @param[in] track Filtered agent state.
     * @param[in] intent Evaluated intent prior weights.
     * @param[in] options Resolved PredictionOptions.
     * @return AgentPrediction with matching @c modes and @c weights.
     */
    static AgentPrediction Predict(const TrackState& track,
                                   const IntentDistribution& intent,
                                   const proto::PredictionOptions& options);

private:
    MultimodalPredictor() = delete;
};

}  // namespace autonomy::prediction::predictor
