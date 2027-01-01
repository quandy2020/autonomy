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

#pragma once

/**
 * @file velocity_profile.hpp
 * @brief Limit path speeds by curvature and longitudinal acceleration.
 */

#include "autonomy/planning/planner/fields2cover/types.hpp"

namespace autonomy::planning::planner::fields2cover {

/**
 * @brief Cap moving speeds using the absolute heading change per metre.
 *
 * Both sides of a bend receive the lower limit. Direction changes, spins and
 * zero-length markers do not define a moving arc. Existing lower speeds stay
 * unchanged. Use zero to disable either constraint.
 * @param[in,out] path Sampled metric path. Geometry and direction are
 * preserved.
 * @param[in] max_angular_speed Maximum moving yaw rate in radians per second.
 * @param[in] max_lateral_accel Maximum lateral acceleration in metres/s².
 * @throws std::invalid_argument For a negative or nonfinite limit.
 */
void ApplyCurvatureSpeedLimits(F2CPath* path, double max_angular_speed,
                               double max_lateral_accel);

/**
 * @brief Apply a forward-backward trapezoidal velocity profile in place.
 *
 * SPIN states receive zero linear velocity; sharp turns and segment endpoints
 * are limited by the available braking distance. A terminal work segment
 * retains positive speed, while a zero-length stop has zero speed.
 * @param[in,out] path States to update. Null and empty inputs are ignored.
 * @param[in] cruise_vel Maximum linear speed in metres per second.
 * @param[in] turn_vel Speed cap for turns, edges and docking.
 * @param[in] max_accel Positive acceleration limit in metres per second
 * squared.
 * @param[in] max_decel Positive braking limit in metres per second squared.
 * @param[in] max_angular_speed Optional moving yaw rate limit [rad/s].
 * @param[in] max_lateral_accel Optional lateral acceleration limit [m/s²].
 * @throws std::invalid_argument For invalid speed or acceleration limits.
 */
void ApplyTrapezoidalVelocityProfile(F2CPath* path, double cruise_vel,
                                     double turn_vel, double max_accel,
                                     double max_decel,
                                     double max_angular_speed = 0.0,
                                     double max_lateral_accel = 0.0);

}  // namespace autonomy::planning::planner::fields2cover
