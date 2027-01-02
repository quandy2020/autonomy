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
 * @file multimodal_predictor.cpp
 * @brief Generate multi-modal nav_msgs::Agent velocity hypotheses
 *        (implementation).
 */

#include "autonomy/prediction/predictor/multimodal_predictor.hpp"

#include <cmath>

namespace autonomy::prediction::predictor {
namespace {

automsgs::msgs::nav_msgs::Agent MakeAgentMode(const TrackState& track,
                                                double vx, double vy) {
    automsgs::msgs::nav_msgs::Agent agent;
    agent.set_id(track.id);
    agent.set_radius(track.radius);
    auto* pos = agent.mutable_position()->mutable_position();
    pos->set_x(track.x);
    pos->set_y(track.y);
    auto* vel = agent.mutable_velocity()->mutable_linear();
    vel->set_x(vx);
    vel->set_y(vy);
    return agent;
}

}  // namespace

AgentPrediction MultimodalPredictor::Predict(
    const TrackState& track, const IntentDistribution& intent,
    const proto::PredictionOptions& options) {
    AgentPrediction out;
    out.id = track.id;
    out.weights = intent.weights;

    if (intent.weights.size() == 1) {
        out.modes.push_back(MakeAgentMode(track, track.vx, track.vy));
        return out;
    }

    if (intent.weights.size() == 2) {
        // Stationary agent with known yaw: [0]=StayStill, [1]=StartForward.
        const double v_start = options.stationary_start_speed();
        out.modes.reserve(2);
        out.modes.push_back(MakeAgentMode(track, 0.0, 0.0));
        out.modes.push_back(MakeAgentMode(track, v_start * std::cos(track.yaw),
                                          v_start * std::sin(track.yaw)));
        return out;
    }

    // Order matches IntentEvaluator: [0]=Nominal, [1]=Left, [2]=Right, [3]=Yield.
    const double spread = options.lateral_spread_rad();
    const double c = std::cos(spread);
    const double s = std::sin(spread);
    const double yield_scale = options.yield_speed_scale();

    out.modes.reserve(4);
    out.modes.push_back(MakeAgentMode(track, track.vx, track.vy));
    out.modes.push_back(MakeAgentMode(track, c * track.vx - s * track.vy,
                                      s * track.vx + c * track.vy));
    out.modes.push_back(MakeAgentMode(track, c * track.vx + s * track.vy,
                                      -s * track.vx + c * track.vy));
    out.modes.push_back(MakeAgentMode(track, yield_scale * track.vx,
                                      yield_scale * track.vy));
    return out;
}

}  // namespace autonomy::prediction::predictor
