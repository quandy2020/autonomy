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
 * @file prediction_visualizer.cpp
 * @brief Convert PredictionSnapshot into autoviz MarkerArray (implementation).
 */

#include "autonomy/prediction/common/prediction_visualizer.hpp"

#include <algorithm>

namespace autonomy::prediction {

PredictionVisualizer::MarkerArray PredictionVisualizer::ToMarkerArray(
    const PredictionSnapshot& snapshot, double horizon) {
    using Marker = automsgs::msgs::visualization_msgs::Marker;
    MarkerArray out;
    if (!snapshot.healthy || snapshot.frame_id.empty() || !(horizon > 0.0))
        return out;

    int id = 0;
    for (const auto& agent : snapshot.agents) {
        if (agent.modes.empty())
            continue;
        // 1. Current agent footprint cylinder.
        const auto& base = agent.modes[0];
        auto* body = out.add_markers();
        body->mutable_header()->set_frame_id(snapshot.frame_id);
        body->set_ns("prediction_agents");
        body->set_id(id++);
        body->set_type(Marker::CYLINDER);
        body->set_action(Marker::ADD);
        body->mutable_pose()->mutable_orientation()->set_w(1.0);
        *body->mutable_pose()->mutable_position() = base.position().position();
        body->mutable_pose()->mutable_position()->set_z(0.5);
        const double diam = std::max(0.1, 2.0 * base.radius());
        body->mutable_scale()->set_x(diam);
        body->mutable_scale()->set_y(diam);
        body->mutable_scale()->set_z(1.0);
        body->mutable_color()->set_r(1.0f);
        body->mutable_color()->set_g(0.6f);
        body->mutable_color()->set_b(0.15f);
        body->mutable_color()->set_a(0.75f);

        // 2. Multi-modal predicted trajectory rays (alpha scaled by weight).
        for (std::size_t m = 0; m < agent.modes.size(); ++m) {
            const auto& mode = agent.modes[m];
            const double w =
                m < agent.weights.size() ? agent.weights[m] : 1.0;
            auto* ray = out.add_markers();
            ray->mutable_header()->set_frame_id(snapshot.frame_id);
            ray->set_ns("prediction_modes");
            ray->set_id(id++);
            ray->set_type(Marker::LINE_STRIP);
            ray->set_action(Marker::ADD);
            ray->mutable_pose()->mutable_orientation()->set_w(1.0);
            ray->mutable_scale()->set_x(0.03);
            ray->mutable_color()->set_r(1.0f);
            ray->mutable_color()->set_g(0.45f);
            ray->mutable_color()->set_b(0.1f);
            ray->mutable_color()->set_a(
                static_cast<float>(std::clamp(0.25 + 0.75 * w, 0.25, 1.0)));
            const auto& p0 = mode.position().position();
            const auto& v = mode.velocity().linear();
            auto* start = ray->add_points();
            start->set_x(p0.x());
            start->set_y(p0.y());
            start->set_z(0.1);
            auto* end = ray->add_points();
            end->set_x(p0.x() + horizon * v.x());
            end->set_y(p0.y() + horizon * v.y());
            end->set_z(0.1);
        }
    }
    return out;
}

}  // namespace autonomy::prediction
