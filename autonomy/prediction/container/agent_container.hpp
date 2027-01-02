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
 * @file agent_container.hpp
 * @brief Frame-validated dynamic agent tracking container with velocity
 *        smoothing, stale-track expiration, and perception health monitoring.
 */

#pragma once

#include <unordered_map>
#include <vector>

#include "automsgs/msgs/nav_msgs/agents.pb.h"
#include "autonomy/prediction/common/prediction_types.hpp"

namespace autonomy::prediction::container {

/**
 * @class autonomy::prediction::container::AgentContainer
 * @brief Maintains filtered dynamic agent tracks in one fixed planning frame.
 */
class AgentContainer final
{
public:
    /**
     * @brief Construct a container with resolved prediction options.
     * @param[in] options Resolved PredictionOptions.
     */
    explicit AgentContainer(proto::PredictionOptions options);

    /**
     * @brief Ingest one synchronized nav_msgs::Agents observation.
     * @param[in] agents Agent snapshot in the configured planning frame.
     * @return True on valid frame, monotonic timestamp, and valid agent IDs.
     */
    bool Update(const automsgs::msgs::nav_msgs::Agents& agents);

    /**
     * @brief Check whether recent perception updates are within
     *        @c stale_timeout_sec of @p query_time.
     * @param[in] query_time Current planning clock timestamp (s).
     * @return True when perception is fresh and healthy.
     */
    bool IsHealthy(double query_time) const;

    /**
     * @brief Collect active tracks in deterministic ascending ID order.
     * @param[out] tracks Output filtered track list.
     */
    void GetActiveTracks(std::vector<TrackState>& tracks) const;

    /** @brief Return the timestamp of the last accepted observation (s). */
    double LastObservationTime() const { return last_time_; }

    /** @brief Discard all stored tracks and reset timestamps. */
    void Reset();

private:
    proto::PredictionOptions options_;
    double last_time_ = 0.0;
    bool has_observation_ = false;
    std::unordered_map<int, TrackState> tracks_;
};

}  // namespace autonomy::prediction::container
