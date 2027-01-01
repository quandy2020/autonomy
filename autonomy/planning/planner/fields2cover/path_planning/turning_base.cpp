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
 * @file turning_base.cpp
 * @brief Normalize, cache and transform robot turns between swaths.
 *
 * Ported from Fields2Cover (BSD-3, Wageningen University).
 */

#include "autonomy/planning/planner/fields2cover/path_planning/turning_base.hpp"

namespace autonomy::planning::planner::fields2cover::pp {

std::vector<double> TurningBase::TransformToNormalTurn(
    const F2CPoint& start_pos, double start_angle, const F2CPoint& end_pos,
    double end_angle) {
    double endpoint_distance = start_pos.Distance(end_pos);
    auto dir = end_pos - start_pos;
    auto angle = F2CPoint::Mod2pi(dir.GetAngleFromPoint());
    bool inverted{false};
    start_angle = F2CPoint::Mod2pi(start_angle - angle);
    end_angle = F2CPoint::Mod2pi(end_angle - angle);
    if (start_angle > boost::math::constants::pi<double>()) {
        start_angle = F2CPoint::Mod2pi(-start_angle);
        end_angle = F2CPoint::Mod2pi(-end_angle);
        inverted = true;
    }
    return {endpoint_distance, angle, start_angle, end_angle,
            static_cast<double>(inverted)};
}

F2CPath TurningBase::CreateTurn(const F2CRobot& robot,
                                const F2CPoint& start_pos, double start_angle,
                                const F2CPoint& end_pos, double end_angle) {
    const auto turn_values =
        TransformToNormalTurn(start_pos, start_angle, end_pos, end_angle);
    const double endpoint_distance = turn_values[0];
    const double rotation_angle = turn_values[1];
    const double local_start_angle = turn_values[2];
    const double local_end_angle = turn_values[3];
    const bool inverted = turn_values[4] != 0.0;

    F2CPath path;
    if (using_cache_) {
        path = CreateTurnIfNotCached(robot, endpoint_distance,
                                     local_start_angle, local_end_angle);
    } else {
        path = CreateSimpleTurn(robot, endpoint_distance, local_start_angle,
                                local_end_angle);
    }
    if (path.size() <= 1) {
        return F2CPath();
    }

    const F2CPoint origin(0.0, 0.0);
    for (auto& state : path) {
        if (inverted) {
            state.point.SetY(-state.point.GetY());
            state.angle = F2CPoint::Mod2pi(-state.angle);
        }
        state.point = origin.RotateFromPoint(rotation_angle, state.point) + start_pos;
        state.angle = F2CPoint::Mod2pi(state.angle + rotation_angle);
    }

    CorrectPath(path, start_pos, end_pos);
    return path;
}

void TurningBase::CorrectPath(F2CPath& path, const F2CPoint& start_pos,
                              const F2CPoint& end_pos, float max_error_dist) {
    if (path.size() < 2) {
        return;
    }

    auto IsNear = [max_error_dist](const F2CPoint& a, const F2CPoint& b) {
        return (a.Distance(b) < max_error_dist);
    };
    if (IsNear(path[0].point, start_pos)) {
        path[0].point = start_pos;
    }
    if (IsNear(path.back().point, end_pos)) {
        path.back().point = end_pos;
    }
}

F2CPath TurningBase::CreateTurnIfNotCached(const F2CRobot& robot,
                                           double endpoint_distance,
                                           double start_angle,
                                           double end_angle) {
    const TurnKey key{static_cast<int>(1e3 * robot.GetMaxCurv()),
                      static_cast<int>(1e3 * robot.GetMaxDiffCurv()),
                      static_cast<int>(1e3 * endpoint_distance),
                      static_cast<int>(1e3 * start_angle),
                      static_cast<int>(1e3 * end_angle),
                      robot.GetTurnVel(),
                      robot.GetCruiseVel()};
    const auto it = path_cache_.find(key);
    if (it != path_cache_.end()) {
        return it->second;
    }
    auto path =
        CreateSimpleTurn(robot, endpoint_distance, start_angle, end_angle);
    path_cache_.emplace(key, path);
    return path;
}

bool TurningBase::IsTurnValid(const types::Path& path, double endpoint_distance,
                              double end_angle, double max_dist,
                              double max_rot_error) {
    for (auto&& s : path) {
        if (s.point.GetY() < -max_dist) {
            return false;
        }
    }
    F2CPoint end_point = path.AtEnd();
    return (cos(path.back().angle - end_angle) >= 1 - max_rot_error) &&
           (fabs(end_point.GetX() - endpoint_distance) < max_dist) &&
           (fabs(end_point.GetY()) < max_dist);
}

bool TurningBase::HasContinuousCurvature() const {
    return false;
}

bool TurningBase::AllowsReverse() const {
    return false;
}

bool TurningBase::AllowsInPlaceTurn() const {
    return false;
}

double TurningBase::GetDiscretization() const {
    return this->discretization_;
}

void TurningBase::SetDiscretization(double distance) {
    if (discretization_ == distance)
        return;
    path_cache_.clear();
    discretization_ = distance;
}

bool TurningBase::GetUsingCache() const {
    return this->using_cache_;
}

void TurningBase::SetUsingCache(bool enabled) {
    if (!enabled)
        path_cache_.clear();
    using_cache_ = enabled;
}

}  // namespace autonomy::planning::planner::fields2cover::pp
