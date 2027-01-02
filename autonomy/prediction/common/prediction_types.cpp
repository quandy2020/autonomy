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
 * @file prediction_types.cpp
 * @brief Default option resolution for prediction types (implementation).
 */

#include "autonomy/prediction/common/prediction_types.hpp"

namespace autonomy::prediction {

proto::PredictionOptions DefaultPredictionOptions() {
    proto::PredictionOptions o;
    o.set_planning_frame("map");
    o.set_frequency_hz(10.0);
    o.set_history_window_sec(1.0);
    o.set_stale_timeout_sec(0.5);
    o.set_velocity_alpha(0.4);
    o.set_lateral_spread_rad(0.35);
    o.set_min_moving_speed(0.05);
    o.set_default_agent_radius(0.25);
    o.set_yield_speed_scale(0.35);
    o.set_max_agent_speed(5.0);
    o.set_stationary_start_speed(0.4);
    o.set_stationary_start_prob(0.2);
    o.set_agents_topic("/agents");
    o.set_odom_topic("/odom");
    o.set_predicted_agents_topic("/prediction/agents");
    o.set_markers_topic("/prediction/markers");
    o.set_visualization_horizon_sec(3.0);
    return o;
}

proto::PredictionOptions ResolvePredictionOptions(
    const proto::PredictionOptions& raw) {
    proto::PredictionOptions o = DefaultPredictionOptions();
    if (raw.has_planning_frame())
        o.set_planning_frame(raw.planning_frame());
    if (raw.has_frequency_hz())
        o.set_frequency_hz(raw.frequency_hz());
    if (raw.has_history_window_sec())
        o.set_history_window_sec(raw.history_window_sec());
    if (raw.has_stale_timeout_sec())
        o.set_stale_timeout_sec(raw.stale_timeout_sec());
    if (raw.has_velocity_alpha())
        o.set_velocity_alpha(raw.velocity_alpha());
    if (raw.has_lateral_spread_rad())
        o.set_lateral_spread_rad(raw.lateral_spread_rad());
    if (raw.has_min_moving_speed())
        o.set_min_moving_speed(raw.min_moving_speed());
    if (raw.has_default_agent_radius())
        o.set_default_agent_radius(raw.default_agent_radius());
    if (raw.has_yield_speed_scale())
        o.set_yield_speed_scale(raw.yield_speed_scale());
    if (raw.has_max_agent_speed())
        o.set_max_agent_speed(raw.max_agent_speed());
    if (raw.has_stationary_start_speed())
        o.set_stationary_start_speed(raw.stationary_start_speed());
    if (raw.has_stationary_start_prob())
        o.set_stationary_start_prob(raw.stationary_start_prob());
    if (raw.has_agents_topic())
        o.set_agents_topic(raw.agents_topic());
    if (raw.has_odom_topic())
        o.set_odom_topic(raw.odom_topic());
    if (raw.has_predicted_agents_topic())
        o.set_predicted_agents_topic(raw.predicted_agents_topic());
    if (raw.has_markers_topic())
        o.set_markers_topic(raw.markers_topic());
    if (raw.has_visualization_horizon_sec())
        o.set_visualization_horizon_sec(raw.visualization_horizon_sec());
    return o;
}

}  // namespace autonomy::prediction
