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
 * @file prediction_types.hpp
 * @brief Native C++ data structures and option resolvers for multi-modal
 *        dynamic agent prediction.
 */

#pragma once

#include <cstddef>
#include <functional>
#include <string>
#include <vector>

#include "automsgs/msgs/nav_msgs/agent.pb.h"
#include "autonomy/prediction/proto/prediction_options.pb.h"

namespace autonomy::prediction {

/**
 * @brief Optional static point-disc occupancy predicate (returns true when
 *        (x, y) with footprint @p radius is collision-free in the planning frame).
 */
using FreeCheck = std::function<bool(double, double, double)>;

/**
 * @brief Filtered planar state of one tracked dynamic agent.
 */
struct TrackState {
    int id = 0;
    double last_time = 0.0;
    double x = 0.0;
    double y = 0.0;
    double vx = 0.0;
    double vy = 0.0;
    double yaw = 0.0;
    bool has_yaw = false;
    float radius = 0.25f;
    std::size_t hits = 0;
};

/**
 * @brief Stable-order multi-modal intent prior weights for one agent.
 *
 * Moving agents use fixed order: [0]=Nominal, [1]=Left, [2]=Right, [3]=Yield.
 * Stationary agents use a single mode: [0]=Nominal.
 */
struct IntentDistribution {
    std::vector<double> weights;
};

/**
 * @brief Multi-modal prediction for one dynamic agent, directly compatible
 *        with autonomy::planning::behavior::AgentModes.
 */
struct AgentPrediction {
    int id = 0;
    std::vector<automsgs::msgs::nav_msgs::Agent> modes;
    std::vector<double> weights;
};

/**
 * @brief Synchronized prediction snapshot in a fixed planning frame.
 */
struct PredictionSnapshot {
    std::string frame_id;
    double observation_time = 0.0;
    bool healthy = false;
    std::vector<AgentPrediction> agents;
};

/**
 * @brief Return default prediction options for mobile robots.
 * @return Fully populated proto3 PredictionOptions message.
 */
proto::PredictionOptions DefaultPredictionOptions();

/**
 * @brief Populate omitted optional fields in @p raw with defaults while
 *        preserving explicit values.
 * @param[in] raw Caller-supplied partial or full PredictionOptions.
 * @return Resolved PredictionOptions with all fields set.
 */
proto::PredictionOptions ResolvePredictionOptions(
    const proto::PredictionOptions& raw);

}  // namespace autonomy::prediction
