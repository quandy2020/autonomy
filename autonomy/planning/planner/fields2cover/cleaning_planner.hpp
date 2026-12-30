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

  /// Compute the planned footprint after routing. Polygon operations are opt-in.
  bool evaluate_coverage{false};
  /// Try one additional pass over uncovered components before returning home.
  bool enable_supplemental_pass{false};
  /// Ignore smaller components during recovery only, in square metres.
  double min_gap_area{0.01};

  /// Angular speed limit for moving segments [rad/s]. Zero disables it.
  double max_angular_speed{0.0};
  /// Lateral acceleration limit [m/s^2]. Zero disables it.
  double max_lateral_accel{0.0};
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
 * @brief Incremental centre-sampled estimate for one append-only work trace.
 *
 * Only cells inside a new sweep are classified. Each cell is tested against
 * the target at most once, including holes. Use EvaluateCoverage for final
 * reporting, since small features can fall between cell centres.
 */
class CoverageGrid {
 public:
  /**
   * @param[in] target Nonempty cleaning area in Cartesian metres.
   * @param[in] tool_width Positive physical sweep width in metres.
   * @throws std::invalid_argument for invalid width or bounds.
   */
  CoverageGrid(const F2CCells& target, double tool_width);

  /// Incorporate one flat-ended work observation. Replays are idempotent.
  void Observe(const F2CPathState& state);

  /// Estimated unique swept area in square metres.
  double CoveredArea() const { return covered_ * resolution_ * resolution_; }

  /// Actual cell size in metres after applying the memory budget.
  double Resolution() const { return resolution_; }

 private:
  F2CCells target_;
  double half_width_;
  double origin_x_;
  double origin_y_;
  double resolution_;
  int columns_;
  int rows_;
  std::vector<unsigned char> visited_;
  size_t covered_{0};
};

/**
 * @brief Flat-ended tool sweep clipped to the original cleaning target.
 *
 * Areas are in square metres. Unreachable patches remain in the denominator.
 */
struct CoverageReport {
  double target_area{0.0};
  double covered_area{0.0};
  double coverage_ratio{0.0};
  F2CCells uncovered;
};

/**
 * @brief Measure work segments without counting travel or repeated passes twice.
 * @param[in] target Cleanable polygons after applying exclusion zones.
 * @param[in] path Planned or executed states tagged with tool activity.
 * @param[in] tool_width Physical cleaning width in metres, independent of spacing.
 * @return Coverage of the supplied path only. Empty targets have ratio zero.
 * @throws std::invalid_argument If the tool width is nonpositive or nonfinite.
 */
CoverageReport EvaluateCoverage(const F2CCells& target, const F2CPath& path,
                                double tool_width);

/**
 * @brief Clip recovery strips to feasible robot-centre positions.
 * For nonrectangular patches, compare long-edge and crosswise alternatives
 * by covered area, preferring fewer strips when their coverage is equivalent.
 * @param[in] uncovered Remaining target polygons in map coordinates.
 * @param[in] centers Admissible robot centres after clearance and exclusions.
 * @param[in] tool_width Effective tool width in metres.
 * @param[in] min_gap_area Minimum clipped component area in square metres.
 * @return Unordered strips. Callers must validate approaches before execution.
 * @throws std::invalid_argument For invalid width or area thresholds.
 */
F2CSwaths GenerateGapSwaths(const F2CCells& uncovered, const F2CCells& centers,
                            double tool_width, double min_gap_area);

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
  /// On resume this measures only the newly planned path.
  std::optional<CoverageReport> coverage;
  size_t supplemental_swaths{0};
};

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
 * @brief Cap moving speeds using the absolute heading change per metre.
 *
 * Both sides of a bend receive the lower limit. Direction changes, spins and
 * zero-length markers do not define a moving arc. Existing lower speeds stay
 * unchanged. Use zero to disable either constraint.
 * @param[in,out] path Sampled metric path. Geometry and direction are preserved.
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
 * @param[in] max_accel Positive acceleration limit in metres per second squared.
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
