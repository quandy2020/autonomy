/* Copyright 2026 The Openbot Authors. */
/**
 * @file viewpoint_evaluator.hpp
 * @brief Multi-sensor prediction from planar candidate viewpoints.
 */
#pragma once

#include <memory>
#include <vector>

#include "autonomy/planning/planner/tare_planner/observation/sensor_visibility_model.hpp"
#include "autonomy/planning/planner/tare_planner/viewpoint/viewpoint.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {
/**
 * @brief Predicts coverage using measured candidate-floor sensor elevation.
 */
class ViewpointEvaluator
{
public:
    /**
     * @brief Creates an evaluator with at least one actual sensor model.
     * @param[in] models Configured sensor-specific coverage predictors.
     */
    explicit ViewpointEvaluator(
        std::vector<std::shared_ptr<const SensorVisibilityModel>> models);

    /**
     * @brief Predicts contributions from a planar candidate.
     *
     * Sensor elevation is relative to the finite measured floor height at the
     * candidate XY cell. The executable viewpoint and all route ownership
     * remain planar.
     *
     * @param[in] pose Candidate base pose in the map frame.
     * @param[in] coverage Stable requirements and measured coverage ledger.
     * @param[in] map Measured geometry, including the candidate's floor.
     * @param[in] active_sensors Sources allowed to contribute.
     * @param[in] quality Reliability multipliers applied to predictions.
     * @param[in] include_completed Whether to evaluate confirmed requirements.
     * @return Predicted contributions from the eligible sensor models.
     */
    std::vector<CoverageContribution> Predict(
        const Pose2d& pose, const CoverageState& coverage,
        const MapReadView& map, perception::SensorMask active_sensors,
        const ObservationQuality& quality = {},
        bool include_completed = false) const;

private:
    // Configured source-specific visibility predictors.
    std::vector<std::shared_ptr<const SensorVisibilityModel>> models_;
};
}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
