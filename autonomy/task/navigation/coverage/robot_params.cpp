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
 * @file robot_params.cpp
 * @brief Native complete-coverage robot params implementation.
 */

#include "autonomy/task/navigation/coverage/robot_params.hpp"

#include "autonomy/task/navigation/coverage/generator_utils.hpp"
namespace autonomy::task::coverage {
RobotParams::RobotParams(const Configuration& c)
    : robot_(c.robot_width, c.operation_width) {
  Positive(c.robot_width, "robot_width");
  Positive(c.operation_width, "operation_width");
  Positive(c.min_turning_radius, "min_turning_radius");
  Positive(c.linear_curv_change, "linear_curv_change");
  Positive(c.cruise_speed, "cruise_speed");
  Positive(c.turn_speed, "turn_speed");
  if (c.max_linear_accel != 0.0 || c.max_linear_decel != 0.0) {
    Positive(c.max_linear_accel, "max_linear_accel");
    Positive(c.max_linear_decel, "max_linear_decel");
  }
  if (c.max_angular_accel != 0.0) {
    Positive(c.max_angular_accel, "max_angular_accel");
  }
  if (c.max_angular_speed != 0.0) {
    Positive(c.max_angular_speed, "max_angular_speed");
  }
  if (c.max_lateral_accel != 0.0) {
    Positive(c.max_lateral_accel, "max_lateral_accel");
  }
  robot_.SetMinTurningRadius(c.min_turning_radius);
  robot_.SetMaxDiffCurv(c.linear_curv_change);
  robot_.SetCruiseVel(c.cruise_speed);
  robot_.SetTurnVel(c.turn_speed);
}

}  // namespace autonomy::task::coverage
