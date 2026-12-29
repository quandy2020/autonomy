/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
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
 * @file tracker.cpp
 * @brief L0 multi-object constant-velocity tracker.
 */

#include "robot/perception/tracker.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace autoloop {
namespace robot {

common::Status Tracker::Init() { return Init(0.8, 2, 3); }

common::Status Tracker::Init(double gate_dist_m, uint32_t min_hits,
                             uint32_t max_missed) {
    if (!std::isfinite(gate_dist_m) || gate_dist_m <= 0.0 || min_hits == 0) {
        return common::Status::Error("invalid tracker config");
    }
    gate_dist_m_ = gate_dist_m;
    min_hits_ = min_hits;
    max_missed_ = max_missed;
    tracks_.clear();
    next_id_ = 1;
    ok_ = true;
    return common::Status::OK();
}

common::Status Tracker::Update(
    double dt_sec, const std::vector<DetectedObstacle>& detections) {
    if (!ok_) {
        return common::Status::Error("tracker not initialized");
    }
    if (!std::isfinite(dt_sec) || dt_sec <= 0.0) {
        return common::Status::Error("invalid dt_sec");
    }

    // 1. Constant-velocity prediction.
    for (auto& t : tracks_) {
        t.x += t.vx * dt_sec;
        t.y += t.vy * dt_sec;
        ++t.missed;
    }

    // 2. Greedy nearest-neighbor association within gate.
    std::vector<uint8_t> det_used(detections.size(), 0);
    for (auto& t : tracks_) {
        double best_d = gate_dist_m_;
        int best_j = -1;
        for (size_t j = 0; j < detections.size(); ++j) {
            if (det_used[j]) continue;
            const double d =
                std::hypot(detections[j].cx - t.x, detections[j].cy - t.y);
            if (d <= best_d) {
                best_d = d;
                best_j = static_cast<int>(j);
            }
        }
        if (best_j >= 0) {
            det_used[static_cast<size_t>(best_j)] = 1;
            const auto& det = detections[static_cast<size_t>(best_j)];
            const double meas_vx = (det.cx - t.x) / dt_sec;
            const double meas_vy = (det.cy - t.y) / dt_sec;
            // Alpha-beta filter update.
            t.x = t.x + 0.7 * (det.cx - t.x);
            t.y = t.y + 0.7 * (det.cy - t.y);
            t.vx = 0.6 * t.vx + 0.4 * meas_vx;
            t.vy = 0.6 * t.vy + 0.4 * meas_vy;
            t.radius_m = det.radius_m;
            t.missed = 0;
            ++t.hits;
            if (t.hits >= min_hits_) {
                t.confirmed = true;
            }
        }
    }

    // 3. Prune stale tracks.
    tracks_.erase(
        std::remove_if(tracks_.begin(), tracks_.end(),
                       [this](const TrackedObject& t) {
                           return t.missed > max_missed_;
                       }),
        tracks_.end());

    // 4. Spawn new tentative tracks for unmatched detections.
    for (size_t j = 0; j < detections.size(); ++j) {
        if (det_used[j]) continue;
        TrackedObject nt;
        nt.id = next_id_++;
        nt.x = detections[j].cx;
        nt.y = detections[j].cy;
        nt.radius_m = detections[j].radius_m;
        nt.hits = 1;
        nt.confirmed = (min_hits_ <= 1);
        tracks_.push_back(nt);
    }
    return common::Status::OK();
}

}  // namespace robot
}  // namespace autoloop
