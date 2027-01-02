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
 * @file prediction_server.hpp
 * @brief Top-level multi-modal dynamic agent prediction server feeding
 *        autonomy/planning/behavior.
 */

#pragma once

#include <memory>

#include "automsgs/msgs/nav_msgs/agents.pb.h"
#include "autonomy/common/macros.hpp"
#include "autonomy/prediction/common/prediction_interface.hpp"
#include "autonomy/prediction/common/prediction_types.hpp"
#include "autonomy/prediction/pipeline/prediction_pipeline.hpp"

namespace autonomy {
namespace prediction {

/**
 * @class autonomy::prediction::PredictionServer
 * @brief Thread-safe prediction server managing dynamic agent tracking,
 *        multi-modal intent evaluation, and synchronized snapshot queries.
 */
class PredictionServer : public common::PredictionInterface
{
public:
    AUTONOMY_SMART_PTR_DEFINITIONS(PredictionServer)

    /**
     * @brief Construct a PredictionServer with resolved options.
     * @param[in] options Partial or full proto3 PredictionOptions.
     */
    explicit PredictionServer(const proto::PredictionOptions& options);

    /** @brief Destructor. */
    ~PredictionServer() override;

    /**
     * @brief Ingest one synchronized nav_msgs::Agents observation.
     * @param[in] agents Agent snapshot in the configured planning frame.
     * @return True when frame, timestamp, and agent fields are valid.
     */
    bool UpdateAgents(const automsgs::msgs::nav_msgs::Agents& agents);

    /**
     * @brief Generate a multi-modal prediction snapshot at @p query_time.
     * @param[in] query_time Current planning clock timestamp (s).
     * @param[in] ego_x Current ego robot X position (m).
     * @param[in] ego_y Current ego robot Y position (m).
     * @param[out] snapshot Output synchronized prediction snapshot.
     * @param[in] is_free Optional static occupancy predicate for map-aware mode
     *                    filtering.
     * @return True when perception is healthy and @p snapshot is populated.
     */
    bool Predict(double query_time, double ego_x, double ego_y,
                 PredictionSnapshot& snapshot,
                 const FreeCheck& is_free = {}) const;

    /**
     * @brief Check whether recent perception updates are fresh.
     * @param[in] query_time Current planning clock timestamp (s).
     * @return True if within @c stale_timeout_sec.
     */
    bool IsHealthy(double query_time) const;

    /** @brief Reset all tracked agent state and timestamps. */
    void Reset();

protected:
    proto::PredictionOptions options_;
    std::unique_ptr<pipeline::PredictionPipeline> pipeline_;
};

}  // namespace prediction
}  // namespace autonomy
