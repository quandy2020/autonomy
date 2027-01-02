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
 * @file prediction_server.cpp
 * @brief Top-level multi-modal dynamic agent prediction server (implementation).
 */

#include "autonomy/prediction/prediction_server.hpp"

namespace autonomy {
namespace prediction {

PredictionServer::PredictionServer(const proto::PredictionOptions& options)
    : options_(ResolvePredictionOptions(options)),
      pipeline_(std::make_unique<pipeline::PredictionPipeline>(options_)) {}

PredictionServer::~PredictionServer() = default;

bool PredictionServer::UpdateAgents(
    const automsgs::msgs::nav_msgs::Agents& agents) {
    return pipeline_->Update(agents);
}

bool PredictionServer::Predict(double query_time, double ego_x, double ego_y,
                               PredictionSnapshot& snapshot,
                               const FreeCheck& is_free) const {
    return pipeline_->Predict(query_time, ego_x, ego_y, snapshot, is_free);
}

bool PredictionServer::IsHealthy(double query_time) const {
    return pipeline_->IsHealthy(query_time);
}

void PredictionServer::Reset() {
    pipeline_->Reset();
}

}  // namespace prediction
}  // namespace autonomy
