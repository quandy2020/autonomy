/*
 * Copyright 2026 The Openbot Authors (duyongquan)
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
 * @file graph_planner_params.hpp
 * @brief GraphPlanner algorithm parameters.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PLANNING_GRAPH_PLANNER_PARAMS_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PLANNING_GRAPH_PLANNER_PARAMS_HPP_

#include "autonomy/planning/planner/far_planner/scheduler/scheduler_options.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::GraphPlannerParams
 * @brief Goal convergence, momentum, and vote thresholds used by GraphPlanner.
 *
 * Load() copies yaml-aligned Scheduler fields. Getters and setters expose
 * every stored threshold so callers do not touch the private fields.
 */
class GraphPlannerParams {
public:
    /**
     * @brief Construct parameters with original FAR default values.
     */
    GraphPlannerParams();

    /**
     * @brief Fill planner thresholds from master parameters.
     *
     * Momentum distance is half the robot diameter. Autoswitch follows the
     * master attemptable flag.
     *
     * @param[in] scheduler_options Scheduler yaml-aligned parameters.
     */
    void Load(const SchedulerOptions& scheduler_options);

    /** @return Distance at which the robot is treated as having reached the goal. */
    float ConvergeDistance() const { return converge_distance_; }
    /** @param[in] value Distance at which the robot is treated as having reached the goal. */
    void SetConvergeDistance(float value) { converge_distance_ = value; }

    /** @return Radius used to reproject a blocked goal into free space. */
    float AdjustRadius() const { return adjust_radius_; }
    /** @param[in] value Radius used to reproject a blocked goal into free space. */
    void SetAdjustRadius(float value) { adjust_radius_ = value; }

    /** @return Robot travel that expires a momentum path. */
    float MomentumDistance() const { return momentum_distance_; }
    /** @param[in] value Robot travel that expires a momentum path. */
    void SetMomentumDistance(float value) { momentum_distance_ = value; }

    /** @return True when free-nav and attemptable modes may switch automatically. */
    bool IsAutoswitch() const { return is_autoswitch_; }
    /** @param[in] value True when free-nav and attemptable modes may switch automatically. */
    void SetIsAutoswitch(bool value) { is_autoswitch_ = value; }

    /** @return Free-space vote threshold retained from original FAR yaml. */
    int FreeThreshold() const { return free_threshold_; }
    /** @param[in] value Free-space vote threshold retained from original FAR yaml. */
    void SetFreeThreshold(int value) { free_threshold_ = value; }

    /** @return Polygon-vote length used when connecting the goal vertex. */
    int VotesSize() const { return votes_size_; }
    /** @param[in] value Polygon-vote length used when connecting the goal vertex. */
    void SetVotesSize(int value) { votes_size_ = value; }

    /** @return Maximum consecutive cycles that may reuse a recorded path. */
    int MomentumThreshold() const { return momentum_threshold_; }
    /** @param[in] value Maximum consecutive cycles that may reuse a recorded path. */
    void SetMomentumThreshold(int value) { momentum_threshold_ = value; }

private:
    float converge_distance_ = 0.5f;
    float adjust_radius_ = 2.0f;
    float momentum_distance_ = 0.4f;
    bool is_autoswitch_ = true;
    int free_threshold_ = 7;
    int votes_size_ = 3;
    int momentum_threshold_ = 3;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PLANNING_GRAPH_PLANNER_PARAMS_HPP_
