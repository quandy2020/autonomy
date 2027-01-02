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
 * @file agent_container.cpp
 * @brief Frame-validated dynamic agent tracking container (implementation).
 */

#include "autonomy/prediction/container/agent_container.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_set>
#include <utility>

namespace autonomy::prediction::container {

AgentContainer::AgentContainer(proto::PredictionOptions options)
    : options_(std::move(options)) {}

void AgentContainer::Reset() {
    tracks_.clear();
    last_time_ = 0.0;
    has_observation_ = false;
}

bool AgentContainer::Update(const automsgs::msgs::nav_msgs::Agents& agents) {
    const auto& frame = agents.header().frame_id();
    if (!options_.planning_frame().empty() && !frame.empty() &&
        frame != options_.planning_frame()) {
        return false;
    }
    const auto& stamp = agents.header().stamp();
    const double now = stamp.sec() + stamp.nanosec() * 1e-9;
    if (!(now > 0.0) || !std::isfinite(now))
        return false;
    if (has_observation_ && now < last_time_)
        return false;

    const double alpha =
        std::clamp(options_.velocity_alpha(), 0.05, 1.0);
    std::unordered_set<int> seen;
    for (const auto& agent : agents.agents()) {
        const int id = agent.id();
        if (id <= 0 || !seen.insert(id).second)
            return false;
        if (!agent.has_position() || !agent.position().has_position())
            return false;
        const auto& pos = agent.position().position();
        const double x = pos.x();
        const double y = pos.y();
        if (!std::isfinite(x) || !std::isfinite(y))
            return false;
        double vx = agent.velocity().linear().x();
        double vy = agent.velocity().linear().y();
        if (!std::isfinite(vx) || !std::isfinite(vy))
            return false;
        auto clamp_velocity = [&](double& x_vel, double& y_vel) {
            const double max_v = options_.max_agent_speed();
            const double spd = std::hypot(x_vel, y_vel);
            if (max_v > 0.0 && spd > max_v) {
                const double scale = max_v / spd;
                x_vel *= scale;
                y_vel *= scale;
            }
        };
        clamp_velocity(vx, vy);
        const float radius =
            (agent.radius() > 0.0f && std::isfinite(agent.radius()))
                ? agent.radius()
                : static_cast<float>(options_.default_agent_radius());
        double yaw = 0.0;
        bool has_yaw = false;
        if (agent.yaw() != 0.0f && std::isfinite(agent.yaw())) {
            yaw = static_cast<double>(agent.yaw());
            has_yaw = true;
        } else if (agent.position().has_orientation()) {
            const auto& q = agent.position().orientation();
            if (std::isfinite(q.z()) && std::isfinite(q.w()) &&
                std::hypot(q.z(), q.w()) > 0.5) {
                yaw = 2.0 * std::atan2(q.z(), q.w());
                has_yaw = true;
            }
        }

        auto it = tracks_.find(id);
        if (it == tracks_.end()) {
            TrackState state;
            state.id = id;
            state.last_time = now;
            state.x = x;
            state.y = y;
            state.vx = vx;
            state.vy = vy;
            state.yaw = yaw;
            state.has_yaw = has_yaw;
            state.radius = radius;
            state.hits = 1;
            tracks_.emplace(id, state);
        } else {
            TrackState& state = it->second;
            const double dt = now - state.last_time;
            if (dt > 1e-6) {
                // Estimate velocity via finite difference if sensor velocity is zero.
                if (std::hypot(vx, vy) < 1e-6 &&
                    std::hypot(x - state.x, y - state.y) > 1e-4) {
                    vx = (x - state.x) / dt;
                    vy = (y - state.y) / dt;
                    clamp_velocity(vx, vy);
                }
                state.vx = alpha * vx + (1.0 - alpha) * state.vx;
                state.vy = alpha * vy + (1.0 - alpha) * state.vy;
                state.x = x;
                state.y = y;
                if (has_yaw) {
                    state.yaw = yaw;
                    state.has_yaw = true;
                }
                state.last_time = now;
                state.radius = radius;
                ++state.hits;
            }
        }
    }

    // Expire tracks outside the history window.
    const double cutoff = now - options_.history_window_sec();
    for (auto it = tracks_.begin(); it != tracks_.end();) {
        if (it->second.last_time < cutoff)
            it = tracks_.erase(it);
        else
            ++it;
    }

    last_time_ = now;
    has_observation_ = true;
    return true;
}

bool AgentContainer::IsHealthy(double query_time) const {
    if (!has_observation_ || !(query_time > 0.0) || !std::isfinite(query_time))
        return false;
    const double age = query_time - last_time_;
    return age >= -1e-6 && age <= options_.stale_timeout_sec();
}

void AgentContainer::GetActiveTracks(std::vector<TrackState>& tracks) const {
    tracks.clear();
    tracks.reserve(tracks_.size());
    for (const auto& entry : tracks_)
        tracks.push_back(entry.second);
    std::sort(tracks.begin(), tracks.end(),
              [](const TrackState& a, const TrackState& b) {
                  return a.id < b.id;
              });
}

}  // namespace autonomy::prediction::container
