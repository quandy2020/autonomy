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
 * @file prediction_visualizer.hpp
 * @brief Convert PredictionSnapshot multi-modal agent hypotheses into
 *        automsgs visualization_msgs::MarkerArray for autoviz.
 */

#pragma once

#include "automsgs/msgs/visualization_msgs/marker_array.pb.h"
#include "autonomy/prediction/common/prediction_types.hpp"

namespace autonomy::prediction {

/**
 * @class autonomy::prediction::PredictionVisualizer
 * @brief Stateless converter building autoviz MarkerArrays for predicted
 *        multi-modal agent velocity fans.
 */
class PredictionVisualizer final
{
public:
    using MarkerArray = automsgs::msgs::visualization_msgs::MarkerArray;

    /**
     * @brief Build a MarkerArray showing each agent's footprint cylinder and
     *        probability-weighted multi-modal predicted rays over @p horizon.
     * @param[in] snapshot Synchronized prediction snapshot.
     * @param[in] horizon Prediction horizon to draw in seconds (> 0).
     * @return Populated MarkerArray (empty when @p snapshot is unhealthy).
     */
    static MarkerArray ToMarkerArray(const PredictionSnapshot& snapshot,
                                     double horizon = 3.0);

private:
    PredictionVisualizer() = delete;
};

}  // namespace autonomy::prediction
