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
 * @file differential_drive_turn.cpp
 * @brief Differential-drive turn planner implementation.
 */

#include "autonomy/planning/planner/fields2cover/path_planning/differential_drive_turn.hpp"

#include <algorithm>
#include <cmath>

#include "autonomy/common/math/math_utils.hpp"

namespace autonomy::planning::planner::fields2cover::pp {
namespace {

void AppendSpin(F2CPath* path, const F2CPoint& point, double from_angle,
                double to_angle, double angle_step, double turn_speed) {
    const double delta =
        ::autonomy::common::math::AngleDiff(from_angle, to_angle);
    if (std::fabs(delta) < 1e-4) {
        return;
    }
    const double step = std::max(angle_step, 1e-2);
    const int count =
        std::max(1, static_cast<int>(std::ceil(std::fabs(delta) / step)));
    for (int i = 0; i < count; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(count);
        path->AddState(point, F2CPoint::Mod2pi(from_angle + t * delta), 0.0,
                       types::PathDirection::FORWARD,
                       types::PathSectionType::SPIN, turn_speed);
    }
}

}  // namespace

F2CPath DiffDriveTurn::CreateSimpleTurn(const F2CRobot& robot,
                                        double endpoint_distance,
                                        double start_angle, double end_angle) {
    F2CPath path;
    const double turn_speed = robot.GetTurnVel();
    const double cruise_speed = robot.GetCruiseVel();
    const F2CPoint start_point(0.0, 0.0);
    const F2CPoint end_point(std::max(0.0, endpoint_distance), 0.0);

    if (endpoint_distance < 1e-6) {
        AppendSpin(&path, start_point, start_angle, end_angle, angle_step_,
                   turn_speed);
        if (path.size() == 0) {
            path.AddState(start_point, F2CPoint::Mod2pi(start_angle), 0.0,
                          types::PathDirection::FORWARD,
                          types::PathSectionType::SPIN, turn_speed);
        }
        path.AddState(start_point, F2CPoint::Mod2pi(end_angle), 0.0,
                      types::PathDirection::FORWARD,
                      types::PathSectionType::SPIN, turn_speed);
        return path;
    }

    // Rotate from incoming heading onto the straight leg (angle = 0.0 in local
    // frame).
    AppendSpin(&path, start_point, start_angle, 0.0, angle_step_, turn_speed);

    const double sample_spacing = std::max(discretization_, 1e-3);
    const int steps = std::max(
        1, static_cast<int>(std::ceil(endpoint_distance / sample_spacing)));
    const double segment_length =
        endpoint_distance / static_cast<double>(steps);
    for (int i = 0; i < steps; ++i) {
        const double x = static_cast<double>(i) * segment_length;
        path.AddState(F2CPoint(x, 0.0), 0.0, segment_length,
                      types::PathDirection::FORWARD,
                      types::PathSectionType::TRANSIT, cruise_speed);
    }

    // Rotate from straight leg heading onto outgoing swath heading.
    AppendSpin(&path, end_point, 0.0, end_angle, angle_step_, turn_speed);
    path.AddState(end_point, F2CPoint::Mod2pi(end_angle), 0.0,
                  types::PathDirection::FORWARD, types::PathSectionType::SPIN,
                  turn_speed);
    return path;
}

bool DiffDriveTurn::AllowsInPlaceTurn() const {
    return true;
}

void DiffDriveTurn::SetAngleStep(double step_rad) {
    const double step = std::max(step_rad, 1e-2);
    if (step == angle_step_)
        return;
    path_cache_.clear();
    angle_step_ = step;
}

double DiffDriveTurn::GetAngleStep() const {
    return angle_step_;
}

}  // namespace autonomy::planning::planner::fields2cover::pp
