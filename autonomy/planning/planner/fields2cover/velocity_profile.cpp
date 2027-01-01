/*
 * Copyright 2026 Autodriver contributors duyongquan (quandy2020@126.com)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @file velocity_profile.cpp
 * @brief Limit path speeds by curvature and longitudinal acceleration.
 */

#include "autonomy/planning/planner/fields2cover/velocity_profile.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace autonomy::planning::planner::fields2cover {

void ApplyCurvatureSpeedLimits(F2CPath* path, double max_angular_speed,
                               double max_lateral_accel) {
    if (!std::isfinite(max_angular_speed) || max_angular_speed < 0.0 ||
        !std::isfinite(max_lateral_accel) || max_lateral_accel < 0.0) {
        throw std::invalid_argument(
            "Curvature limits must be finite and nonnegative");
    }
    if (!path || (max_angular_speed == 0.0 && max_lateral_accel == 0.0)) {
        return;
    }
    for (size_t i = 1; i < path->size(); ++i) {
        auto& previous = (*path)[i - 1];
        auto& current = (*path)[i];
        if (previous.type == types::PathSectionType::SPIN ||
            current.type == types::PathSectionType::SPIN ||
            previous.dir != current.dir || previous.len <= 0.0 ||
            current.len <= 0.0) {
            continue;
        }
        const double angle =
            F2CPoint::GetAngleDiffAbs(previous.angle, current.angle);
        if (angle <= 1e-12) {
            continue;
        }
        // Each heading describes a straight chord. Use the shorter adjacent
        // distance so a long work strip cannot mask a tight entry into a turn.
        const double radius = std::min(previous.len, current.len) / angle;
        double limit = std::numeric_limits<double>::infinity();
        if (max_angular_speed > 0.0) {
            limit = max_angular_speed * radius;
        }
        if (max_lateral_accel > 0.0) {
            limit = std::min(limit, std::sqrt(max_lateral_accel * radius));
        }
        previous.velocity = std::min(previous.velocity, limit);
        current.velocity = std::min(current.velocity, limit);
    }
}

void ApplyTrapezoidalVelocityProfile(F2CPath* path, double cruise_vel,
                                     double turn_vel, double max_accel,
                                     double max_decel, double max_angular_speed,
                                     double max_lateral_accel) {
    if (path == nullptr || path->size() == 0) {
        return;
    }
    const size_t n = path->size();
    for (double limit : {cruise_vel, turn_vel, max_accel, max_decel}) {
        if (!std::isfinite(limit) || limit <= 0.0) {
            throw std::invalid_argument(
                "Motion limits must be finite and positive");
        }
    }
    const double v_cruise = cruise_vel;
    const double v_turn = std::min(turn_vel, v_cruise);

    ApplyCurvatureSpeedLimits(path, max_angular_speed, max_lateral_accel);
    std::vector<double> vel(n, v_cruise);
    for (size_t i = 0; i < n; ++i) {
        const auto& st = (*path)[i];
        // A lower tool or manoeuvre speed remains binding even on straight
        // paths.
        if (!std::isfinite(st.velocity) || st.velocity < 0.0 ||
            !std::isfinite(st.len) || st.len < 0.0) {
            throw std::invalid_argument("Invalid velocity profile state");
        }
        vel[i] = std::min(vel[i], st.velocity);
        if (st.type == types::PathSectionType::SPIN) {
            vel[i] = 0.0;
            continue;
        }
        if (st.type == types::PathSectionType::TURN ||
            st.type == types::PathSectionType::EDGE ||
            st.type == types::PathSectionType::DOCK) {
            vel[i] = std::min(vel[i], v_turn);
        }
        if (i + 1 < n) {
            const auto& next = (*path)[i + 1];
            if (next.type == types::PathSectionType::SPIN ||
                next.dir != st.dir ||
                F2CPoint::GetAngleDiffAbs(st.angle, next.angle) > 0.2) {
                vel[i] = std::min(vel[i], v_turn);
            }
        }
    }
    vel.front() = std::min(vel.front(), v_turn);
    if (path->back().len == 0.0)
        vel.back() = 0.0;

    // A reversal or explicit stop separates independent speed profiles. A
    // zero-length marker with a positive speed is only a geometric join.
    const auto stop = [](const F2CPathState& state) {
        return state.type == types::PathSectionType::SPIN ||
               (state.len == 0.0 && state.velocity == 0.0);
    };
    size_t previous = n;
    bool restart = false;
    for (size_t i = 0; i < n; ++i) {
        const auto& current = (*path)[i];
        if (stop(current)) {
            restart = true;
            continue;
        }
        if (current.len == 0.0)
            continue;
        if (restart ||
            (previous != n && (*path)[previous].dir != current.dir)) {
            vel[i] = std::min(vel[i], std::sqrt(2.0 * max_accel * current.len));
        } else if (previous != n) {
            const double reachable =
                std::sqrt(vel[previous] * vel[previous] +
                          2.0 * max_accel * (*path)[previous].len);
            vel[i] = std::min(vel[i], reachable);
        }
        restart = false;
        previous = i;
    }

    // Brake to rest at the end, at explicit stops and before each reversal.
    size_t next = n;
    for (size_t i = n; i-- > 0;) {
        const auto& current = (*path)[i];
        if (stop(current)) {
            next = n;
            continue;
        }
        if (current.len == 0.0)
            continue;
        const double target =
            next != n && current.dir == (*path)[next].dir ? vel[next] : 0.0;
        const double allowed =
            std::sqrt(target * target + 2.0 * max_decel * current.len);
        vel[i] = std::min(vel[i], allowed);
        next = i;
    }

    for (size_t i = 0; i < n; ++i) {
        (*path)[i].velocity = vel[i];
    }
}

}  // namespace autonomy::planning::planner::fields2cover
