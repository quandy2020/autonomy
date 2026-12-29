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
 * @file parameter_handler.hpp
 * @brief DynamicGraph and GraphMessenger algorithm parameters.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_GRAPH_PARAMETER_HANDLER_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_GRAPH_PARAMETER_HANDLER_HPP_

#include <string>

#include "autonomy/common/macros.hpp"
#include "autonomy/planning/planner/far_planner/scheduler/scheduler_options.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::ParameterHandler
 * @brief Vote, filter, encode, and match thresholds for DynamicGraph and GraphMessenger.
 *
 * Load() copies yaml-aligned Scheduler fields and the active PlannerContext
 * margins. Getters and setters expose every stored threshold so callers do
 * not touch the private fields.
 */
class ParameterHandler {
public:
    /**
     * @brief SharedPtr / ConstSharedPtr aliases and Class::make_shared().
     */
    AUTONOMY_SMART_PTR_DEFINITIONS(ParameterHandler)

    /**
     * @brief Construct parameters with an empty frame and zeroed numeric fields.
     *
     * Call Load() after PlannerContext is bound and populated. Until then the
     * thresholds stay at their defaults.
     */
    ParameterHandler();

    /**
     * @brief Fill graph and messenger thresholds from master parameters.
     *
     * Vote length, clear counter, finalize count, and filter pool come from
     * @p scheduler_options. Filter margins, the similar-connection heading, and
     * the frontier perimeter come from the active PlannerContext. The import
     * match radius reuses the position-filter margin.
     *
     * Scheduler must bind and populate PlannerContext before this call.
     *
     * @param[in] scheduler_options Scheduler yaml-aligned parameters.
     */
    void Load(const SchedulerOptions& scheduler_options);

    /**
     * @brief Consecutive misses that mark a vertex for clearing.
     *
     * DynamicGraph increments a vertex miss counter when ReevaluateCorner()
     * fails. Internavigation waypoints use twice this threshold.
     *
     * @return Clear-counter threshold.
     */
    int ClearCounterThreshold() const { return clear_counter_threshold_; }

    /**
     * @brief Set the consecutive-miss threshold that marks a vertex for clearing.
     *
     * @param[in] value Consecutive misses that mark a vertex for clearing.
     */
    void SetClearCounterThreshold(int value) { clear_counter_threshold_ = value; }

    /**
     * @brief Vote or inlier count that finalizes a vertex or frontier.
     *
     * Also used as the frontier vote-queue length, the trajectory miss limit,
     * and the out-of-range contour lifetime.
     *
     * @return Finalize threshold.
     */
    int FinalizeThreshold() const { return finalize_threshold_; }

    /**
     * @brief Set the vote or inlier count that finalizes a vertex or frontier.
     *
     * @param[in] value Vote or inlier count that finalizes a vertex or frontier.
     */
    void SetFinalizeThreshold(int value) { finalize_threshold_ = value; }

    /**
     * @brief History length used by position and direction filters.
     *
     * Older samples are dropped once the history exceeds this length.
     *
     * @return Filter pool size.
     */
    int PoolSize() const { return pool_size_; }

    /**
     * @brief Set the history length used by position and direction filters.
     *
     * @param[in] value History length used by position and direction filters.
     */
    void SetPoolSize(int value) { pool_size_ = value; }

    /**
     * @brief Length of polygon and contour vote queues.
     *
     * Odometry polygon votes use a shorter queue of ceil(VotesSize() / 3).
     *
     * @return Vote-queue length.
     */
    int VotesSize() const { return votes_size_; }

    /**
     * @brief Set the length of polygon and contour vote queues.
     *
     * @param[in] value Length of polygon and contour vote queues.
     */
    void SetVotesSize(int value) { votes_size_ = value; }

    /**
     * @brief Maximum heading difference, in radians, for similar connections.
     *
     * DynamicGraph stores the cosine of this angle and suppresses a candidate
     * edge when a shorter neighbor already lies inside the cone.
     *
     * @return Connect-angle threshold in radians.
     */
    float ConnectAngleThreshold() const { return connect_angle_threshold_; }

    /**
     * @brief Set the maximum heading difference for similar connections.
     *
     * @param[in] value Maximum heading difference, in radians.
     */
    void SetConnectAngleThreshold(float value) { connect_angle_threshold_ = value; }

    /**
     * @brief Position inlier radius used by the RANSAC filter.
     *
     * Samples farther than this radius from the consensus position are
     * treated as outliers.
     *
     * @return Position inlier radius.
     */
    float FilterPositionMargin() const { return filter_position_margin_; }

    /**
     * @brief Set the position inlier radius used by the RANSAC filter.
     *
     * @param[in] value Position inlier radius used by the RANSAC filter.
     */
    void SetFilterPositionMargin(float value) { filter_position_margin_ = value; }

    /**
     * @brief Direction inlier angle used by the RANSAC filter.
     *
     * Surface-direction samples outside this angle from the consensus pair
     * are treated as outliers.
     *
     * @return Direction inlier angle.
     */
    float FilterDirectionMargin() const { return filter_direction_margin_; }

    /**
     * @brief Set the direction inlier angle used by the RANSAC filter.
     *
     * @param[in] value Direction inlier angle used by the RANSAC filter.
     */
    void SetFilterDirectionMargin(float value) { filter_direction_margin_ = value; }

    /**
     * @brief Minimum contour perimeter that can become a frontier.
     *
     * Load() sets this to four times PlannerContext::match_distance. Smaller
     * polygons vote as non-frontiers.
     *
     * @return Frontier perimeter threshold.
     */
    float FrontierPerimeterThreshold() const { return frontier_perimeter_threshold_; }

    /**
     * @brief Set the minimum contour perimeter that can become a frontier.
     *
     * @param[in] value Minimum contour perimeter that can become a frontier.
     */
    void SetFrontierPerimeterThreshold(float value) {
        frontier_perimeter_threshold_ = value;
    }

    /**
     * @brief Frame stamped on the encoded graph.
     *
     * @return Frame id. The reference stays valid until the next SetFrameId()
     *         or Load().
     */
    const std::string& FrameId() const { return frame_id_; }

    /**
     * @brief Set the frame stamped on the encoded graph.
     *
     * @param[in] value Frame stamped on the encoded graph.
     */
    void SetFrameId(const std::string& value) { frame_id_ = value; }

    /**
     * @brief Robot identifier written into the encoded graph.
     *
     * @return Robot id.
     */
    int RobotId() const { return robot_id_; }

    /**
     * @brief Set the robot identifier written into the encoded graph.
     *
     * @param[in] value Robot identifier written into the encoded graph.
     */
    void SetRobotId(int value) { robot_id_ = value; }

    /**
     * @brief Match radius used to reuse an existing vertex.
     *
     * GraphMessenger compares the nearest live vertex against this radius when
     * importing a decoded graph. Load() copies the position-filter margin.
     *
     * @return Match radius.
     */
    float DistanceMargin() const { return distance_margin_; }

    /**
     * @brief Set the match radius used to reuse an existing vertex.
     *
     * @param[in] value Match radius used to reuse an existing vertex.
     */
    void SetDistanceMargin(float value) { distance_margin_ = value; }

private:
    // Consecutive misses that mark a vertex for clearing.
    int clear_counter_threshold_ = 0;
    // Vote or inlier count that finalizes a vertex or frontier.
    int finalize_threshold_ = 0;
    // History length used by position and direction filters.
    int pool_size_ = 0;
    // Length of polygon and contour vote queues.
    int votes_size_ = 0;
    // Maximum heading difference, in radians, for similar connections.
    float connect_angle_threshold_ = 0.f;
    // Position inlier radius used by the RANSAC filter.
    float filter_position_margin_ = 0.f;
    // Direction inlier angle used by the RANSAC filter.
    float filter_direction_margin_ = 0.f;
    // Minimum contour perimeter that can become a frontier.
    float frontier_perimeter_threshold_ = 0.f;
    // Frame stamped on the encoded graph.
    std::string frame_id_;
    // Robot identifier written into the encoded graph.
    int robot_id_ = 0;
    // Match radius used to reuse an existing vertex.
    float distance_margin_ = 0.f;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_GRAPH_PARAMETER_HANDLER_HPP_
