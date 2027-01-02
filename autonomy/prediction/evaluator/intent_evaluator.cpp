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
 * @file intent_evaluator.cpp
 * @brief Context-aware multi-modal intent probability evaluator (implementation).
 */

#include "autonomy/prediction/evaluator/intent_evaluator.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numeric>

namespace autonomy::prediction::evaluator {

IntentDistribution IntentEvaluator::Evaluate(
    const TrackState& track, double ego_x, double ego_y,
    const proto::PredictionOptions& options, const FreeCheck& is_free) {
    IntentDistribution dist;
    constexpr double kProbeHorizon = 0.6;
    constexpr double kBlockedAttenuation = 1e-3;
    const double speed = std::hypot(track.vx, track.vy);
    if (speed < options.min_moving_speed()) {
        if (track.has_yaw && options.stationary_start_speed() > 0.0 &&
            options.stationary_start_prob() > 0.0) {
            const double p_start =
                std::clamp(options.stationary_start_prob(), 1e-3, 0.5);
            double w_still = 1.0 - p_start;
            double w_start = p_start;
            if (is_free) {
                const double vx =
                    options.stationary_start_speed() * std::cos(track.yaw);
                const double vy =
                    options.stationary_start_speed() * std::sin(track.yaw);
                if (!is_free(track.x + kProbeHorizon * vx,
                             track.y + kProbeHorizon * vy, track.radius)) {
                    w_start *= kBlockedAttenuation;
                }
            }
            const double sum = w_still + w_start;
            dist.weights = {w_still / sum, w_start / sum};
        } else {
            dist.weights = {1.0};
        }
        return dist;
    }

    // Fixed mode order: [0]=Nominal, [1]=Left, [2]=Right, [3]=Yield.
    double w_nominal = 0.55;
    double w_left = 0.175;
    double w_right = 0.175;
    double w_yield = 0.10;

    // Context cue: if the agent is heading toward the ego robot within 2.5 m,
    // shift probability mass slightly toward yielding while keeping all modes
    // strictly positive for BeliefFilter.
    const double dx = ego_x - track.x;
    const double dy = ego_y - track.y;
    const double dist_to_ego = std::hypot(dx, dy);
    if (dist_to_ego > 1e-6 && dist_to_ego < 2.5) {
        const double cos_heading =
            (dx * track.vx + dy * track.vy) / (dist_to_ego * speed);
        if (cos_heading > 0.5) {
            const double boost = 0.15 * (1.0 - dist_to_ego / 2.5) * cos_heading;
            w_yield += boost;
            w_nominal -= boost;
        }
    }

    dist.weights = {w_nominal, w_left, w_right, w_yield};

    // Map-aware feasibility filtering: suppress modes heading into static walls
    // while keeping every weight strictly positive and index order invariant.
    if (is_free) {
        const double spread = options.lateral_spread_rad();
        const double c = std::cos(spread);
        const double s = std::sin(spread);
        const double ys = options.yield_speed_scale();
        const std::array<std::pair<double, double>, 4> vels = {{
            {track.vx, track.vy},
            {c * track.vx - s * track.vy, s * track.vx + c * track.vy},
            {c * track.vx + s * track.vy, -s * track.vx + c * track.vy},
            {ys * track.vx, ys * track.vy},
        }};
        for (std::size_t m = 0; m < 4; ++m) {
            const double px = track.x + kProbeHorizon * vels[m].first;
            const double py = track.y + kProbeHorizon * vels[m].second;
            if (!is_free(px, py, track.radius))
                dist.weights[m] *= kBlockedAttenuation;
        }
    }

    const double sum =
        std::accumulate(dist.weights.begin(), dist.weights.end(), 0.0);
    for (double& w : dist.weights)
        w /= sum;
    return dist;
}

}  // namespace autonomy::prediction::evaluator
