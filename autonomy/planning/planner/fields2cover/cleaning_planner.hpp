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
 * @brief Plan or resume a cleaning mission with exclusions and edge passes.
 */

#include "autonomy/planning/planner/fields2cover/cleaning_options.hpp"
#include "autonomy/planning/planner/fields2cover/cleaning_plan.hpp"
#include "autonomy/planning/planner/fields2cover/gap_recovery.hpp"
#include "autonomy/planning/planner/fields2cover/velocity_profile.hpp"

namespace autonomy::planning::planner::fields2cover {

/**
 * @brief Subtract hard no-go zones (and mop-free zones when mopping) from @p field.
 */
F2CCells ApplyExclusionZones(const F2CCells& field,
                             const F2CCells& no_go_zones,
                             const F2CCells& mop_free_zones = F2CCells(),
                             bool is_mopping = false);

/**
 * @brief Build a differential-drive perimeter path with collision-checked links.
 * @param[in] rings Robot-centre polygons, already inset for clearance.
 * @param[in] robot Robot geometry and speeds.
 * @param[in] step_size Maximum straight sampling interval in metres (min 0.01).
 * @return Connected EDGE, SPIN and TRANSIT states.
 * @throws std::runtime_error If a perimeter cannot be reached.
 */
F2CPath BuildEdgeCleanPath(const F2CCells& rings, const F2CRobot& robot,
                           double step_size = 0.1);

/**
 * @brief Plan a full cleaning mission with exclusion zones, edge pass, dock
 *        legs, swath progress spans, and optional velocity profiling.
 * @param[in] robot Motion model and physical tool width.
 * @param[in] field Cleaning target in local metric coordinates.
 * @param[in] opt Mission settings. Clearance is a centreline inset in metres.
 * @return A validated path or an empty path with an error. Success indicates
 *         feasibility, not complete coverage. Inspect the optional report.
 */
CleaningPlan PlanCleaningTask(const F2CRobot& robot, const F2CCells& field,
                              const CleaningOptions& opt = CleaningOptions());

/**
 * @brief Plan a breakpoint-resume mission starting at @p current_pose and
 *        continuing from swath @p next_swath_index of @p previous_plan.
 * @param[in] robot Current motion model.
 * @param[in] previous_plan Saved route with its original exclusions.
 * @param[in] next_swath_index Zero-based global strip index.
 * @param[in] current_pose Current robot centre in map metres.
 * @param[in] current_heading Current heading in radians.
 * @param[in] opt Current exclusions and motion limits.
 * @return Remaining route validated against additional exclusions. The report
 *         covers only this suffix and no new recovery pass is generated.
 */
CleaningPlan PlanResumeFromSwath(const F2CRobot& robot,
                                 const CleaningPlan& previous_plan,
                                 size_t next_swath_index,
                                 const F2CPoint& current_pose,
                                 double current_heading,
                                 const CleaningOptions& opt = CleaningOptions());

/**
 * @brief Resume a partially completed strip by arclength in its travel direction.
 * @param[in] robot Current motion model.
 * @param[in] previous_plan Original plan with the complete ordered route.
 * @param[in] swath_index Zero-based index in the original route.
 * @param[in] completed_distance Confirmed work in metres, in [0, strip length).
 * @param[in] current_pose Current robot centre in the map frame.
 * @param[in] current_heading Current heading in radians.
 * @param[in] options Current exclusions, motion limits and dock settings.
 * @return Validated suffix with original strip indices, or an empty failed plan.
 *         The saved route remains intact for subsequent absolute offsets.
 */
CleaningPlan PlanResumeWithinSwath(const F2CRobot& robot,
                                   const CleaningPlan& previous_plan,
                                   size_t swath_index, double completed_distance,
                                   const F2CPoint& current_pose,
                                   double current_heading,
                                   const CleaningOptions& options = {});

}  // namespace autonomy::planning::planner::fields2cover
