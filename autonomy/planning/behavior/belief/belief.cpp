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
 * @file belief.cpp
 * @brief Update independent intent probabilities from time-aligned observations (implementation).
 */
#include "autonomy/planning/behavior/belief/belief.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
namespace autonomy::planning::behavior::detail {
void BeliefFilter::Reset() {
    history_.clear();
    last_time_ = 0;
}
bool BeliefFilter::Update(Request& snapshot, double sigma, double horizon) {
    if (!snapshot.observation_time.has_value())
        return false;
    const double now = *snapshot.observation_time;
    if (!(now > 0) || !std::isfinite(now))
        return false;
    const double dt = now - last_time_;
    if (dt < 0)
        return false;
    std::unordered_map<int, AgentModes> next;
    for (auto& track : snapshot.predictions) {
        const int id = track.modes[0].id();
        if (id <= 0 || next.count(id))
            return false;
        for (const auto& mode : track.modes)
            if (mode.id() != id)
                return false;
        const auto old = history_.find(id);
        if (dt > 0 && dt <= horizon && old != history_.end() &&
            old->second.modes.size() == track.modes.size()) {
            const auto& prior = old->second;
            const auto& observed = track.modes[0].position().position();
            double total = 0;
            for (std::size_t k = 0; k < prior.modes.size(); ++k) {
                const auto& mode = prior.modes[k];
                const auto& origin = mode.position().position();
                const auto& velocity = mode.velocity().linear();
                const double dx = observed.x() - origin.x() - dt * velocity.x();
                const double dy = observed.y() - origin.y() - dt * velocity.y();
                const double error = std::hypot(dx, dy) / sigma;
                // A switching prior and a likelihood floor retain surprising
                // but possible modes.
                const double likelihood =
                    std::max(1e-6, std::exp(-0.5 * error * error));
                const double weight =
                    track.weights[k] * likelihood *
                    (0.9 * prior.weights[k] +
                     0.1 / static_cast<double>(prior.modes.size()));
                if (!(weight > 0) || !std::isfinite(weight))
                    return false;
                total += weight;
                track.weights[k] = weight;
            }
            if (!std::isfinite(total))
                return false;
        } else if (dt == 0 && old != history_.end() &&
                   old->second.weights.size() == track.weights.size()) {
            track.weights = old->second.weights;
        }
        const double sum =
            std::accumulate(track.weights.begin(), track.weights.end(), 0.0);
        for (double& w : track.weights)
            w /= sum;
        next.emplace(id, track);
    }
    history_.swap(next);
    last_time_ = now;
    return true;
}

}  // namespace autonomy::planning::behavior::detail
