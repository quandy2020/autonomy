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
 * @file ssc_corridor.cpp
 * @brief EPSILON-aligned 3D spatio-temporal semantic corridor (SSC) cube
 *        construction and anisotropic inflation (implementation).
 */

#include "autonomy/planning/behavior/optimizer/ssc_corridor.hpp"

#include <algorithm>
#include <cmath>

#include "autonomy/common/math/box2d.hpp"
#include "autonomy/common/math/line_segment2d.hpp"
#include "autonomy/common/math/vec2d.hpp"
#include "autonomy/planning/behavior/model/motion.hpp"
#include "autonomy/planning/behavior/model/scene.hpp"

namespace autonomy::planning::behavior::detail {

bool SscCorridor::IsCubeFree(const SpatioTemporalCube& cube, int step,
                             const Options& o, const Scenario& scene,
                             const MapCheck& map) {
    const double cx = 0.5 * (cube.x_lb + cube.x_ub);
    const double cy = 0.5 * (cube.y_lb + cube.y_ub);
    const double hx = 0.5 * (cube.x_ub - cube.x_lb);
    const double hy = 0.5 * (cube.y_ub - cube.y_lb);
    double max_offset = 0.0;
    for (double off : o.footprint_offsets())
        max_offset = std::max(max_offset, std::abs(off));
    const double inflated_radius = o.radius() + o.margin() + max_offset;

    // 1. Static occupancy check covering the entire cube footprint.
    if (map) {
        Point p0, p1;
        if (hx >= hy) {
            p0.set_x(cx - (hx - hy));
            p0.set_y(cy);
            p1.set_x(cx + (hx - hy));
            p1.set_y(cy);
            if (!map(p0, p1, hy + inflated_radius))
                return false;
        } else {
            p0.set_x(cx);
            p0.set_y(cy - (hy - hx));
            p1.set_x(cx);
            p1.set_y(cy + (hy - hx));
            if (!map(p0, p1, hx + inflated_radius))
                return false;
        }
    }

    // 2. Dynamic moving-disc check over [t_lb, t_ub] reusing common::math::Box2d
    //    and LineSegment2d (exact distance from obstacle sweep to spatial box).
    using autonomy::common::math::Box2d;
    using autonomy::common::math::LineSegment2d;
    using autonomy::common::math::Vec2d;
    const Box2d spatial_box(Vec2d(cx, cy), 0.0, cube.x_ub - cube.x_lb,
                            cube.y_ub - cube.y_lb);
    const double t0 = step * o.dt();
    const double t1 = (step + 1) * o.dt();
    for (const auto& d : scene.obstacles) {
        const auto& pos = d.position().position();
        const auto& vel = d.velocity().linear();
        const Vec2d d0(pos.x() + t0 * vel.x(), pos.y() + t0 * vel.y());
        const Vec2d d1(pos.x() + t1 * vel.x(), pos.y() + t1 * vel.y());
        const LineSegment2d sweep(d0, d1);
        if (spatial_box.DistanceTo(sweep) <= inflated_radius + d.radius())
            return false;
    }
    return true;
}

void SscCorridor::InflateCube(SpatioTemporalCube& cube, int step,
                              const Options& o, const Scenario& scene,
                              const MapCheck& map) {
    const double max_extra = o.ssc_max_inflate() - o.corridor_radius();
    if (!(max_extra > 1e-9))
        return;
    // Adapted from EPSILON SscMap::InflateCubeIn3dGrid: expand each spatial
    // face (+x, -x, +y, -y) independently in discrete steps until blocked.
    constexpr int kMaxRounds = 6;
    const double step_len = max_extra / kMaxRounds;
    bool active[4] = {true, true, true, true};
    for (int round = 0; round < kMaxRounds; ++round) {
        bool any_expanded = false;
        for (int dir = 0; dir < 4; ++dir) {
            if (!active[dir])
                continue;
            SpatioTemporalCube candidate = cube;
            if (dir == 0)
                candidate.x_ub += step_len;
            else if (dir == 1)
                candidate.x_lb -= step_len;
            else if (dir == 2)
                candidate.y_ub += step_len;
            else
                candidate.y_lb -= step_len;
            if (IsCubeFree(candidate, step, o, scene, map)) {
                cube = candidate;
                any_expanded = true;
            } else {
                active[dir] = false;
            }
        }
        if (!any_expanded)
            break;
    }
}

bool SscCorridor::Build(const Branch& branch, const Options& o,
                        const Scenario& scene, const MapCheck& map,
                        std::vector<SpatioTemporalCube>& cubes) {
    const int n = o.steps();
    if (static_cast<int>(branch.trajectory.size()) != n + 1 ||
        !(o.corridor_radius() > 0.0))
        return false;
    cubes.clear();
    cubes.reserve(n);
    const double base_pad = o.corridor_radius() / std::sqrt(2.0);
    Options tube = o;
    tube.set_margin(o.margin() + o.corridor_radius());
    AgentProgress progress;
    for (int i = 0; i < n; ++i) {
        const auto& a = branch.trajectory[i];
        const auto& b = branch.trajectory[i + 1];
        // Certify base swept tube (including multi-circle footprint and
        // reactive yielding if enabled).
        if (!Scene::FootprintFree(a, b, tube, map))
            return false;
        if (!std::isfinite(MotionModel::ProximityLoss(
                a, b, scene, i, tube,
                o.model_yielding() ? &progress : nullptr)))
            return false;
        // Build initial seed cube spanning consecutive seed states.
        SpatioTemporalCube cube;
        cube.x_lb = std::min(a.position.x(), b.position.x()) - base_pad;
        cube.x_ub = std::max(a.position.x(), b.position.x()) + base_pad;
        cube.y_lb = std::min(a.position.y(), b.position.y()) - base_pad;
        cube.y_ub = std::max(a.position.y(), b.position.y()) + base_pad;
        cube.t_lb = i * o.dt();
        cube.t_ub = (i + 1) * o.dt();
        if (o.ssc_max_inflate() > o.corridor_radius())
            InflateCube(cube, i, o, scene, map);
        cubes.push_back(cube);
    }
    return true;
}

}  // namespace autonomy::planning::behavior::detail
