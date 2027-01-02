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
 * @file visualizer.cpp
 * @brief Convert behavior Decision trees and SSC corridors into MarkerArray
 *        messages for autoviz (implementation).
 */

#include "autonomy/planning/behavior/visualizer.hpp"

#include <algorithm>

namespace autonomy::planning::behavior {
namespace {

using Marker = automsgs::msgs::visualization_msgs::Marker;

void InitMarker(Marker* marker, const std::string& frame_id,
                const std::string& ns, int id, Marker::Type type, double r,
                double g, double b, double a) {
    marker->mutable_header()->set_frame_id(frame_id);
    marker->set_ns(ns);
    marker->set_id(id);
    marker->set_type(type);
    marker->set_action(Marker::ADD);
    marker->mutable_pose()->mutable_orientation()->set_w(1.0);
    auto* color = marker->mutable_color();
    color->set_r(static_cast<float>(r));
    color->set_g(static_cast<float>(g));
    color->set_b(static_cast<float>(b));
    color->set_a(static_cast<float>(a));
}

}  // namespace

BehaviorVisualizer::MarkerArray BehaviorVisualizer::ToMarkerArray(
    const Decision& decision, const std::string& frame_id,
    int samples_per_segment) {
    MarkerArray out;
    if (decision.status != kSuccess || frame_id.empty() ||
        samples_per_segment < 1)
        return out;

    int id = 0;

    // 1. Contingency branch discrete trajectories (alpha scaled by probability).
    for (std::size_t j = 0; j < decision.branches.size(); ++j) {
        const auto& branch = decision.branches[j];
        auto* m = out.add_markers();
        const double alpha = std::clamp(0.35 + 0.65 * branch.probability, 0.35, 1.0);
        InitMarker(m, frame_id, "behavior_branches", id++, Marker::LINE_STRIP,
                   0.15, 0.55, 0.95, alpha);
        m->mutable_scale()->set_x(0.03);
        for (const auto& s : branch.trajectory) {
            auto* pt = m->add_points();
            pt->set_x(s.position.x());
            pt->set_y(s.position.y());
            pt->set_z(0.05);
        }
    }

    // 2. Emergency braking fallback trajectory (red).
    if (!decision.fallback.empty()) {
        auto* m = out.add_markers();
        InitMarker(m, frame_id, "behavior_fallback", id++, Marker::LINE_STRIP,
                   0.95, 0.2, 0.2, 0.9);
        m->mutable_scale()->set_x(0.04);
        for (const auto& s : decision.fallback) {
            auto* pt = m->add_points();
            pt->set_x(s.position.x());
            pt->set_y(s.position.y());
            pt->set_z(0.06);
        }
    }

    // 3. Highest-probability branch: SSC corridor cubes & C2 quintic curve.
    if (!decision.branches.empty()) {
        std::size_t best = 0;
        for (std::size_t j = 1; j < decision.branches.size(); ++j) {
            if (decision.branches[j].probability >
                decision.branches[best].probability)
                best = j;
        }
        const auto& branch = decision.branches[best];
        for (const auto& cube : branch.corridor) {
            auto* m = out.add_markers();
            InitMarker(m, frame_id, "behavior_ssc_corridor", id++, Marker::CUBE,
                       0.1, 0.85, 0.75, 0.18);
            auto* pos = m->mutable_pose()->mutable_position();
            pos->set_x(0.5 * (cube.x_lb + cube.x_ub));
            pos->set_y(0.5 * (cube.y_lb + cube.y_ub));
            pos->set_z(0.02);
            auto* scale = m->mutable_scale();
            scale->set_x(std::max(0.01, cube.x_ub - cube.x_lb));
            scale->set_y(std::max(0.01, cube.y_ub - cube.y_lb));
            scale->set_z(0.02);
        }
        if (branch.reference.size() + 1 == branch.trajectory.size()) {
            auto* m = out.add_markers();
            InitMarker(m, frame_id, "behavior_quintic_ref", id++,
                       Marker::LINE_STRIP, 0.1, 0.9, 0.25, 1.0);
            m->mutable_scale()->set_x(0.035);
            for (std::size_t i = 0; i < branch.reference.size(); ++i) {
                const auto& p0 = branch.trajectory[i].position;
                const auto& seg = branch.reference[i];
                const auto& p5 = branch.trajectory[i + 1].position;
                const int end_k = (i + 1 == branch.reference.size())
                                      ? samples_per_segment
                                      : samples_per_segment - 1;
                for (int k = 0; k <= end_k; ++k) {
                    const double t =
                        static_cast<double>(k) / samples_per_segment;
                    const double u = 1.0 - t;
                    const double u2 = u * u, u3 = u2 * u, u4 = u3 * u,
                                 u5 = u4 * u;
                    const double t2 = t * t, t3 = t2 * t, t4 = t3 * t,
                                 t5 = t4 * t;
                    auto* pt = m->add_points();
                    pt->set_x(u5 * p0.x() + 5 * u4 * t * seg.first.x() +
                              10 * u3 * t2 * seg.second.x() +
                              10 * u2 * t3 * seg.third.x() +
                              5 * u * t4 * seg.fourth.x() + t5 * p5.x());
                    pt->set_y(u5 * p0.y() + 5 * u4 * t * seg.first.y() +
                              10 * u3 * t2 * seg.second.y() +
                              10 * u2 * t3 * seg.third.y() +
                              5 * u * t4 * seg.fourth.y() + t5 * p5.y());
                    pt->set_z(0.08);
                }
            }
        }
    }

    return out;
}

}  // namespace autonomy::planning::behavior
