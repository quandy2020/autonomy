/* Copyright 2026 The Openbot Authors. */

/**
 * @file viewpoint.hpp
 * @brief Candidate observation pose with predicted gain and execution costs.
 */
#pragma once
#include "autonomy/planning/planner/tare_planner/coverage/coverage_state.hpp"
#include "autonomy/planning/planner/tare_planner/map_types.hpp"

#include "autonomy/planning/planner/tare_planner/viewpoint/observation_goal.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief A candidate observation pose and its predicted benefit and cost.
 */
struct Viewpoint {
    // Stable candidate identity.
    std::uint64_t id = 0;

    // Candidate pose in the map frame.
    Pose2d pose;

    // World-grid region assigned to the pose.
    std::pair<int, int> region_id;

    // Predicted quality contributions for visible coverage requirements.
    std::vector<CoverageContribution> contributions;

    // Cached predicted gain used by candidate ordering.
    double predicted_gain = 0;

    // Estimated translation time in seconds.
    double travel_time = 0;

    // Estimated rotation time in seconds.
    double turn_time = 0;

    // Estimated sensing time in seconds.
    double observation_time = 0;

    /**
     * @brief Normalize incremental gain by the estimated visit duration.
     * @param[in] gain Marginal coverage gain for this viewpoint.
     * @return Gain per second of travel, turning and observation time.
     */
    double Utility(double gain) const {
        return gain / (travel_time + turn_time + observation_time + 1e-6);
    }
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
