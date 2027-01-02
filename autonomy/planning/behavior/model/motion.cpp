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
 * @file motion.cpp
 * @brief Shared dynamics and losses for simulation and continuous refinement (implementation).
 */
#include "autonomy/planning/behavior/model/motion.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
namespace autonomy::planning::behavior::detail {

void MotionModel::ClampControl(const State& s, const Options& o, double& speed,
                               double& turn) {
    double omega =
        std::clamp(turn / o.dt(), -o.max_yaw_rate(), o.max_yaw_rate());
    if (o.max_yaw_acceleration() > 0.0) {
        const double d_omega = o.max_yaw_acceleration() * o.dt();
        omega = std::clamp(omega, s.yaw_rate - d_omega, s.yaw_rate + d_omega);
    }
    const double dv = o.acceleration() * o.dt();
    const double min_speed = std::max(0.0, s.speed - dv);
    const double max_speed = std::min(o.max_speed(), s.speed + dv);
    if (o.wheel_base() > 0.0) {
        const double max_omega_for_speed =
            2.0 * std::max(0.0, o.max_speed() - min_speed) / o.wheel_base();
        omega = std::clamp(omega, -max_omega_for_speed, max_omega_for_speed);
        const double wheel_cap = std::max(
            0.0, o.max_speed() - 0.5 * o.wheel_base() * std::abs(omega));
        speed = std::clamp(speed, min_speed, std::min(max_speed, wheel_cap));
    } else {
        speed = std::clamp(speed, min_speed, max_speed);
    }
    turn = omega * o.dt();
}

void MotionModel::Integrate(const State& s, double speed, double turn,
                            const Options& o, State& out) {
    const double travel = (speed + s.speed) * 0.5 * o.dt();
    out.position.set_x(s.position.x() + travel * std::cos(s.yaw + 0.5 * turn));
    out.position.set_y(s.position.y() + travel * std::sin(s.yaw + 0.5 * turn));
    out.yaw = s.yaw + turn;
    out.speed = speed;
    out.yaw_rate = turn / o.dt();
}

double MotionModel::MotionLoss(const State& a, const State& b,
                               const Point& goal, const Options& o) {
    return 0.04 * std::abs(b.yaw - a.yaw) + 0.02 * std::abs(b.speed - a.speed) +
           0.2 * o.dt() * Scene::Distance(b.position, goal);
}
double MotionModel::ProximityLoss(const State& a, const State& b,
                                  const Scenario& scene, int step,
                                  const Options& o, AgentProgress* progress) {
    double gap = Scene::kProximity;
    double social_extra = 0.0;
    const std::size_t count = scene.obstacles.size();
    if (progress && progress->time.size() < count)
        progress->time.resize(count, 0.0);
    const double robot_vx = (b.position.x() - a.position.x()) / o.dt();
    const double robot_vy = (b.position.y() - a.position.y()) / o.dt();
    const double mid_x = 0.5 * (a.position.x() + b.position.x());
    const double mid_y = 0.5 * (a.position.y() + b.position.y());
    constexpr std::size_t kStackCap = 32;
    double stack_time[kStackCap];
    std::vector<double> heap_time;
    double* next_time = nullptr;
    if (progress) {
        if (count <= kStackCap) {
            next_time = stack_time;
        } else {
            heap_time.resize(count);
            next_time = heap_time.data();
        }
    }
    for (std::size_t index = 0; index < count; ++index) {
        const auto& d = scene.obstacles[index];
        const double c = Scene::FootprintClearance(a, b, d, step, o);
        if (!(c > 0))
            return std::numeric_limits<double>::infinity();
        gap = std::min(c, gap);
        // Anisotropic frontal personal-space weight and gentle keep-right
        // tie-breaker for moving oncoming pedestrians (mobile social etiquette).
        constexpr double kSocialPassRange = 1.5;
        if (c < kSocialPassRange) {
            const auto& v = d.velocity().linear();
            const double obs_speed = std::hypot(v.x(), v.y());
            if (obs_speed > 0.1) {
                const double t_mid = (step + 0.5) * o.dt();
                const double ox = d.position().position().x() + t_mid * v.x();
                const double oy = d.position().position().y() + t_mid * v.y();
                if (c < Scene::kProximity) {
                    const double rx = mid_x - ox;
                    const double ry = mid_y - oy;
                    const double rdist = std::hypot(rx, ry);
                    if (rdist > 1e-6) {
                        const double cos_front = std::clamp(
                            (rx * v.x() + ry * v.y()) / (rdist * obs_speed),
                            0.0, 1.0);
                        social_extra +=
                            0.25 * cos_front * (Scene::kProximity - c);
                    }
                }
                const double robot_speed = std::hypot(robot_vx, robot_vy);
                if (robot_speed > 0.1 &&
                    (robot_vx * v.x() + robot_vy * v.y()) < 0.0) {
                    // Robot-frame cross product: >0 means obstacle is on robot's
                    // left (robot passes on the right); <0 means robot passes
                    // on the left.
                    const double cross_left =
                        robot_vx * (oy - mid_y) - robot_vy * (ox - mid_x);
                    if (cross_left < 0.0) {
                        social_extra += 0.004 * (kSocialPassRange - c);
                    }
                }
            }
        }
        if (progress) {
            const double time = progress->time[index];
            const auto& v = d.velocity().linear();
            const auto& origin = d.position().position();
            const double px = origin.x() + time * v.x();
            const double py = origin.y() + time * v.y();
            auto yielding_fraction = [&](double other_x, double other_y,
                                         double other_vx, double other_vy,
                                         double combined_radius) {
                const double x = px - other_x;
                const double y = py - other_y;
                const double vx = v.x() - other_vx;
                const double vy = v.y() - other_vy;
                const double approach = std::clamp(
                    -(x * vx + y * vy) / std::max(1e-9, vx * vx + vy * vy), 0.,
                    1.);
                const double separation =
                    std::hypot(x + approach * vx, y + approach * vy);
                return std::clamp(
                    (separation - combined_radius) / Scene::kProximity, 0., 1.);
            };
            // Yield to the ego robot AND reciprocally to other dynamic agents.
            double fraction = yielding_fraction(
                a.position.x(), a.position.y(), robot_vx, robot_vy,
                o.radius() + d.radius() + o.margin());
            for (std::size_t other_idx = 0; other_idx < count; ++other_idx) {
                if (other_idx == index)
                    continue;
                const auto& other = scene.obstacles[other_idx];
                const double other_t = progress->time[other_idx];
                const auto& ov = other.velocity().linear();
                const auto& op = other.position().position();
                fraction = std::min(
                    fraction,
                    yielding_fraction(op.x() + other_t * ov.x(),
                                      op.y() + other_t * ov.y(), ov.x(), ov.y(),
                                      d.radius() + other.radius() +
                                          o.margin()));
            }
            const double duration = o.dt() * fraction;
            const double reactive =
                Scene::SweptGap(a.position, b.position, d, time, duration, o);
            if (!(reactive > 0))
                return std::numeric_limits<double>::infinity();
            gap = std::min(gap, reactive);
            next_time[index] = time + duration;
        }
    }
    if (progress) {
        for (std::size_t i = 0; i < count; ++i)
            progress->time[i] = next_time[i];
    }
    return o.dt() * ((Scene::kProximity - gap) + social_extra);
}

}  // namespace autonomy::planning::behavior::detail
