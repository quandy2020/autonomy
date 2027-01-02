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
 * @file prediction_pipeline.hpp
 * @brief Thread-safe orchestrator chaining AgentContainer -> IntentEvaluator ->
 *        MultimodalPredictor.
 */

#pragma once

#include <mutex>

#include "automsgs/msgs/nav_msgs/agents.pb.h"
#include "autonomy/prediction/common/prediction_types.hpp"
#include "autonomy/prediction/container/agent_container.hpp"

namespace autonomy::prediction::pipeline {

/**
 * @class autonomy::prediction::pipeline::PredictionPipeline
 * @brief Thread-safe prediction pipeline producing synchronized
 *        PredictionSnapshots for behavior planning.
 */
class PredictionPipeline final
{
public:
    /**
     * @brief Construct a pipeline with resolved options.
     * @param[in] options Partial or full PredictionOptions.
     */
    explicit PredictionPipeline(const proto::PredictionOptions& options);

    /**
     * @brief Ingest a new dynamic agent observation batch.
     * @param[in] agents Synchronized HuNav Agents message.
     * @return True if accepted by AgentContainer.
     */
    bool Update(const automsgs::msgs::nav_msgs::Agents& agents);

    /**
     * @brief Generate a multi-modal prediction snapshot at @p query_time.
     * @param[in] query_time Current planning clock time (s).
     * @param[in] ego_x Current ego robot X position (m).
     * @param[in] ego_y Current ego robot Y position (m).
     * @param[out] snapshot Output snapshot (healthy=false if perception is stale).
     * @param[in] is_free Optional static occupancy predicate for map-aware mode
     *                    filtering.
     * @return True when perception is healthy and @p snapshot is valid.
     */
    bool Predict(double query_time, double ego_x, double ego_y,
                 PredictionSnapshot& snapshot,
                 const FreeCheck& is_free = {}) const;

    /**
     * @brief Check whether recent perception updates are fresh.
     * @param[in] query_time Current planning clock time (s).
     * @return True if healthy.
     */
    bool IsHealthy(double query_time) const;

    /** @brief Reset tracked agent history. */
    void Reset();

private:
    proto::PredictionOptions options_;
    mutable std::mutex mutex_;
    container::AgentContainer container_;
};

}  // namespace autonomy::prediction::pipeline
