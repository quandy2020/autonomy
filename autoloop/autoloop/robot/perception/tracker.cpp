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
 * @brief L0 multi-object constant-velocity tracker (automsgs Detection2DArray).
 */

#include "robot/perception/tracker.hpp"

#include <algorithm>
#include <cmath>
#include <string>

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
    double dt_sec,
    const automsgs::msgs::vision_msgs::Detection2DArray& detections) {
    if (!ok_) {
        return common::Status::Error("tracker not initialized");
    }
    if (!std::isfinite(dt_sec) || dt_sec <= 0.0) {
        return common::Status::Error("invalid dt_sec");
    }

    for (auto& t : tracks_) {
        t.x += t.vx * dt_sec;
        t.y += t.vy * dt_sec;
        ++t.missed;
    }

    const int n_det = detections.detections_size();
    std::vector<uint8_t> det_used(static_cast<size_t>(n_det), 0);
    for (auto& t : tracks_) {
        double best_d = gate_dist_m_;
        int best_j = -1;
        for (int j = 0; j < n_det; ++j) {
            if (det_used[static_cast<size_t>(j)]) continue;
            const auto& pos = detections.detections(j).bbox().center().position();
            const double d = std::hypot(pos.x() - t.x, pos.y() - t.y);
            if (d <= best_d) {
                best_d = d;
                best_j = j;
            }
        }
        if (best_j >= 0) {
            det_used[static_cast<size_t>(best_j)] = 1;
            const auto& bb = detections.detections(best_j).bbox();
            const double cx = bb.center().position().x();
            const double cy = bb.center().position().y();
            const double meas_vx = (cx - t.x) / dt_sec;
            const double meas_vy = (cy - t.y) / dt_sec;
            t.x = t.x + 0.7 * (cx - t.x);
            t.y = t.y + 0.7 * (cy - t.y);
            t.vx = 0.6 * t.vx + 0.4 * meas_vx;
            t.vy = 0.6 * t.vy + 0.4 * meas_vy;
            t.radius_m = 0.5 * std::max(bb.size_x(), bb.size_y());
            t.missed = 0;
            ++t.hits;
            if (t.hits >= min_hits_) {
                t.confirmed = true;
            }
        }
    }

    tracks_.erase(
        std::remove_if(tracks_.begin(), tracks_.end(),
                       [this](const TrackedObject& t) {
                           return t.missed > max_missed_;
                       }),
        tracks_.end());

    for (int j = 0; j < n_det; ++j) {
        if (det_used[static_cast<size_t>(j)]) continue;
        const auto& bb = detections.detections(j).bbox();
        TrackedObject nt;
        nt.id = next_id_++;
        nt.x = bb.center().position().x();
        nt.y = bb.center().position().y();
        nt.radius_m = 0.5 * std::max(bb.size_x(), bb.size_y());
        nt.hits = 1;
        nt.confirmed = (min_hits_ <= 1);
        tracks_.push_back(nt);
    }
    return common::Status::OK();
}

automsgs::msgs::vision_msgs::Detection2DArray Tracker::ConfirmedDetections()
    const {
    automsgs::msgs::vision_msgs::Detection2DArray out;
    out.mutable_header()->set_frame_id("base_link");
    for (const auto& t : tracks_) {
        if (!t.confirmed) continue;
        auto* det = out.add_detections();
        det->mutable_header()->set_frame_id("base_link");
        det->set_id("track_" + std::to_string(t.id));
        auto* bb = det->mutable_bbox();
        bb->mutable_center()->mutable_position()->set_x(t.x);
        bb->mutable_center()->mutable_position()->set_y(t.y);
        bb->set_size_x(2.0 * t.radius_m);
        bb->set_size_y(2.0 * t.radius_m);
        auto* res = det->add_results();
        res->mutable_hypothesis()->set_class_id("tracked_obstacle");
        res->mutable_hypothesis()->set_score(1.0);
    }
    return out;
}

}  // namespace robot
}  // namespace autoloop
