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
 * @file prediction_pipeline.cpp
 * @brief Thread-safe prediction pipeline orchestrator (implementation).
 */

#include "autonomy/prediction/pipeline/prediction_pipeline.hpp"

#include <vector>

#include "autonomy/prediction/evaluator/intent_evaluator.hpp"
#include "autonomy/prediction/predictor/multimodal_predictor.hpp"

namespace autonomy::prediction::pipeline {

PredictionPipeline::PredictionPipeline(const proto::PredictionOptions& options)
    : options_(ResolvePredictionOptions(options)), container_(options_) {}

bool PredictionPipeline::Update(
    const automsgs::msgs::nav_msgs::Agents& agents) {
    std::lock_guard<std::mutex> lock(mutex_);
    return container_.Update(agents);
}

bool PredictionPipeline::Predict(double query_time, double ego_x, double ego_y,
                                 PredictionSnapshot& snapshot,
                                 const FreeCheck& is_free) const {
    snapshot = PredictionSnapshot{};
    snapshot.frame_id = options_.planning_frame();
    std::vector<TrackState> tracks;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!container_.IsHealthy(query_time))
            return false;
        snapshot.observation_time = container_.LastObservationTime();
        snapshot.healthy = true;
        container_.GetActiveTracks(tracks);
    }
    snapshot.agents.reserve(tracks.size());
    for (const auto& track : tracks) {
        const auto intent = evaluator::IntentEvaluator::Evaluate(
            track, ego_x, ego_y, options_, is_free);
        snapshot.agents.push_back(
            predictor::MultimodalPredictor::Predict(track, intent, options_));
    }
    return true;
}

bool PredictionPipeline::IsHealthy(double query_time) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return container_.IsHealthy(query_time);
}

void PredictionPipeline::Reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    container_.Reset();
}

}  // namespace autonomy::prediction::pipeline
