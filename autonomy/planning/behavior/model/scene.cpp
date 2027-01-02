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
 * @file scene.cpp
 * @brief Validate scene snapshots and check moving discs in relative space (implementation).
 */
#include "autonomy/planning/behavior/model/scene.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace autonomy::planning::behavior::detail {
double Scene::Distance(const Point& a, const Point& b) {
    return std::hypot(a.x() - b.x(), a.y() - b.y());
}

// Check both planar coordinates.
bool Scene::Finite(const Point& p) {
    return std::isfinite(p.x()) && std::isfinite(p.y());
}

bool Scene::ValidAgent(const Obstacle& d) {
    return d.has_position() && d.position().has_position() &&
           Finite(d.position().position()) &&
           std::isfinite(d.velocity().linear().x()) &&
           std::isfinite(d.velocity().linear().y()) && d.radius() >= 0 &&
           std::isfinite(d.radius());
}

bool Scene::Reachable(const Point& robot, const Obstacle& d, const Options& o) {
    double extra_reach = 0.0;
    for (double offset : o.footprint_offsets())
        extra_reach = std::max(extra_reach, std::abs(offset));
    const double reach =
        (o.max_speed() +
         std::hypot(d.velocity().linear().x(), d.velocity().linear().y())) *
        o.dt() * o.steps();
    return Distance(robot, d.position().position()) <=
           reach + extra_reach + o.radius() + o.margin() + d.radius() +
               kProximity;
}

bool Scene::Prepare(const Request& r, const Options& o,
                    std::vector<Scenario>& scenes) {
    scenes = r.scenarios;
    if (scenes.empty())
        scenes.emplace_back();
    double total = 0;
    for (auto& scene : scenes) {
        if (!(scene.weight > 0))
            return false;
        total += scene.weight;
        for (const auto& d : scene.obstacles)
            if (!ValidAgent(d))
                return false;
        auto unreachable = [&](const Obstacle& d) {
            return !Reachable(r.robot.position, d, o);
        };
        auto& discs = scene.obstacles;
        discs.erase(std::remove_if(discs.begin(), discs.end(), unreachable),
                    discs.end());
    }
    if (!std::isfinite(total))
        return false;
    for (auto& scene : scenes)
        scene.weight /= total;
    return true;
}

double Scene::Clearance(const Point& a, const Point& b, const Obstacle& d,
                        int step, const Options& o) {
    return SweptGap(a, b, d, step * o.dt(), o.dt(), o);
}

bool Scene::FootprintFree(const State& a, const State& b, const Options& o,
                          const MapCheck& is_free) {
    if (!is_free)
        return true;
    const double rad = o.radius() + o.margin();
    if (o.footprint_offsets_size() == 0)
        return is_free(a.position, b.position, rad);
    const double ca = std::cos(a.yaw), sa = std::sin(a.yaw);
    const double cb = std::cos(b.yaw), sb = std::sin(b.yaw);
    Point pa, pb;
    for (double offset : o.footprint_offsets()) {
        pa.set_x(a.position.x() + offset * ca);
        pa.set_y(a.position.y() + offset * sa);
        pb.set_x(b.position.x() + offset * cb);
        pb.set_y(b.position.y() + offset * sb);
        if (!is_free(pa, pb, rad))
            return false;
    }
    return true;
}

double Scene::FootprintClearance(const State& a, const State& b,
                                 const Obstacle& d, int step,
                                 const Options& o) {
    if (o.footprint_offsets_size() == 0)
        return Clearance(a.position, b.position, d, step, o);
    const double ca = std::cos(a.yaw), sa = std::sin(a.yaw);
    const double cb = std::cos(b.yaw), sb = std::sin(b.yaw);
    double best = std::numeric_limits<double>::infinity();
    Point pa, pb;
    for (double offset : o.footprint_offsets()) {
        pa.set_x(a.position.x() + offset * ca);
        pa.set_y(a.position.y() + offset * sa);
        pb.set_x(b.position.x() + offset * cb);
        pb.set_y(b.position.y() + offset * sb);
        best = std::min(best, Clearance(pa, pb, d, step, o));
    }
    return best;
}
double Scene::SweptGap(const Point& a, const Point& b, const Obstacle& d,
                       double t, double duration, const Options& o) {
    const auto& position = d.position().position();
    const auto& velocity = d.velocity().linear();
    const double x = a.x() - position.x() - t * velocity.x();
    const double y = a.y() - position.y() - t * velocity.y();
    const double dx = b.x() - a.x() - duration * velocity.x();
    const double dy = b.y() - a.y() - duration * velocity.y();
    const double length2 = dx * dx + dy * dy;
    const double u =
        length2 == 0 ? 0 : std::clamp(-(x * dx + y * dy) / length2, 0.0, 1.0);
    return std::hypot(x + u * dx, y + u * dy) - d.radius() - o.radius() -
           o.margin();
}

}  // namespace autonomy::planning::behavior::detail
