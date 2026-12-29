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
 * @file cleaning_planner.hpp
 * @brief Task-level cleaning planner extensions (zones, edge clean, dock,
 *        breakpoint resume, and trapezoidal velocity profiling).
 */

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include "autonomy/planning/planner/fields2cover/fields2cover.hpp"

namespace autonomy::planning::planner::fields2cover {

/**
 * @brief Configuration for a cleaning-robot mission built on top of Fields2Cover.
 */
struct CleaningOptions {
  Options planner_options{};

  bool enable_edge_clean{true};
  double edge_step_size{0.1};  // [m]

  std::optional<F2CPoint> dock_point;
  double dock_heading{0.0};
  bool return_to_dock{true};

  F2CCells no_go_zones;
  F2CCells mop_free_zones;
  bool is_mopping{false};

  bool apply_velocity_profile{true};
  double max_accel{0.5};   // [m/s^2]
  double max_decel{0.5};   // [m/s^2]
  double turn_speed{0.25}; // [m/s]
};

/**
 * @brief State index span in CleaningPlan::path corresponding to one swath.
 */
struct SwathSpan {
  size_t swath_index{0};
  size_t start_state{0};
  size_t end_state{0};  // exclusive
};

/**
 * @brief Result returned by PlanCleaningTask / PlanResumeFromSwath.
 */
struct CleaningPlan {
  bool ok{false};
  std::string error;
  F2CCells navigable_area;
  F2CRoute route;
  F2CPath path;
  std::vector<SwathSpan> swath_spans;
};

/**
 * @brief Subtract hard no-go zones (and mop-free zones when mopping) from @p field.
 */
F2CCells ApplyExclusionZones(const F2CCells& field,
                             const F2CCells& no_go_zones,
                             const F2CCells& mop_free_zones = F2CCells(),
                             bool is_mopping = false);

/**
 * @brief Build discretized wall-following EDGE states along every ring of @p rings.
 */
F2CPath BuildEdgeCleanPath(const F2CCells& rings, const F2CRobot& robot,
                           double step_size = 0.1);

/**
 * @brief Apply a forward-backward trapezoidal velocity profile in place.
 *
 * SPIN states receive zero linear velocity; sharp turns and segment endpoints
 * are clamped to @p turn_vel and decelerated smoothly using @p max_decel.
 */
void ApplyTrapezoidalVelocityProfile(F2CPath* path, double cruise_vel,
                                     double turn_vel, double max_accel,
                                     double max_decel);

/**
 * @brief Plan a full cleaning mission with exclusion zones, edge pass, dock
 *        legs, swath progress spans, and optional velocity profiling.
 */
CleaningPlan PlanCleaningTask(const F2CRobot& robot, const F2CCells& field,
                              const CleaningOptions& opt = CleaningOptions());

/**
 * @brief Plan a breakpoint-resume mission starting at @p current_pose and
 *        continuing from swath @p next_swath_index of @p previous_plan.
 */
CleaningPlan PlanResumeFromSwath(const F2CRobot& robot,
                                 const CleaningPlan& previous_plan,
                                 size_t next_swath_index,
                                 const F2CPoint& current_pose,
                                 double current_heading,
                                 const CleaningOptions& opt = CleaningOptions());

}  // namespace autonomy::planning::planner::fields2cover
