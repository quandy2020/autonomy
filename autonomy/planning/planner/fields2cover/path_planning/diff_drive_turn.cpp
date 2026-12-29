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
 * @file diff_drive_turn.cpp
 * @brief Differential-drive turn planner implementation.
 */

#include "autonomy/planning/planner/fields2cover/path_planning/diff_drive_turn.hpp"

#include <algorithm>
#include <cmath>

namespace autonomy::planning::planner::fields2cover::pp {
namespace {

double NormalizeSignedAngle(double angle) {
  double a = std::fmod(angle + M_PI, 2.0 * M_PI);
  if (a < 0.0) {
    a += 2.0 * M_PI;
  }
  return a - M_PI;
}

void AppendSpin(F2CPath* path, const F2CPoint& point, double from_angle,
    double to_angle, double angle_step, double turn_vel) {
  const double delta = NormalizeSignedAngle(to_angle - from_angle);
  if (std::fabs(delta) < 1e-4) {
    return;
  }
  const double step = std::max(angle_step, 1e-2);
  const int count = std::max(1, static_cast<int>(std::ceil(std::fabs(delta) / step)));
  for (int i = 0; i < count; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(count);
    path->AddState(point, F2CPoint::Mod2pi(from_angle + t * delta), 0.0,
        types::PathDirection::FORWARD, types::PathSectionType::SPIN, turn_vel);
  }
}

}  // namespace

F2CPath DiffDriveTurn::CreateSimpleTurn(const F2CRobot& robot,
    double dist_start_pos, double start_angle, double end_angle) {
  F2CPath path;
  const double turn_vel = robot.GetTurnVel();
  const double cruise_vel = robot.GetCruiseVel();
  const F2CPoint p_start(0.0, 0.0);
  const F2CPoint p_end(std::max(0.0, dist_start_pos), 0.0);

  if (dist_start_pos < 1e-6) {
    AppendSpin(&path, p_start, start_angle, end_angle, angle_step_, turn_vel);
    if (path.size() == 0) {
      path.AddState(p_start, F2CPoint::Mod2pi(start_angle), 0.0,
          types::PathDirection::FORWARD, types::PathSectionType::SPIN, turn_vel);
    }
    path.AddState(p_start, F2CPoint::Mod2pi(end_angle), 0.0,
        types::PathDirection::FORWARD, types::PathSectionType::SPIN, turn_vel);
    return path;
  }

  // Rotate from incoming heading onto the straight leg (angle = 0.0 in local frame).
  AppendSpin(&path, p_start, start_angle, 0.0, angle_step_, turn_vel);

  const double ds = std::max(discretization, 1e-3);
  const int steps = std::max(1, static_cast<int>(std::ceil(dist_start_pos / ds)));
  const double seg_len = dist_start_pos / static_cast<double>(steps);
  for (int i = 0; i < steps; ++i) {
    const double x = static_cast<double>(i) * seg_len;
    path.AddState(F2CPoint(x, 0.0), 0.0, seg_len,
        types::PathDirection::FORWARD, types::PathSectionType::TRANSIT, cruise_vel);
  }

  // Rotate from straight leg heading onto outgoing swath heading.
  AppendSpin(&path, p_end, 0.0, end_angle, angle_step_, turn_vel);
  path.AddState(p_end, F2CPoint::Mod2pi(end_angle), 0.0,
      types::PathDirection::FORWARD, types::PathSectionType::SPIN, turn_vel);
  return path;
}

bool DiffDriveTurn::AllowsInPlaceTurn() const {
  return true;
}

void DiffDriveTurn::SetAngleStep(double step_rad) {
  angle_step_ = std::max(step_rad, 1e-2);
}

double DiffDriveTurn::GetAngleStep() const {
  return angle_step_;
}

}  // namespace autonomy::planning::planner::fields2cover::pp
