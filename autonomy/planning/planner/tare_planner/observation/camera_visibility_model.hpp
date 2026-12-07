/* Copyright 2026 The Openbot Authors. */

/**
 * @file camera_visibility_model.hpp
 * @brief Calibrated RGB-D visibility prediction for coverage targets.
 */
#pragma once

#include "autonomy/planning/planner/tare_planner/observation/sensor_visibility_model.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {
/**
 * @brief Predict coverage from calibrated RGB-D observations.
 */
class CameraVisibilityModel final : public SensorVisibilityModel {
public:
    /**
     * @brief Validate camera intrinsics and installation extrinsics.
     * @param[in] camera Depth calibration including image bounds and range.
     * @param[in] base_from_camera Optical-frame transform in the robot base frame.
     * @throws std::invalid_argument If calibration or the transform is invalid.
     */
    CameraVisibilityModel(perception::CameraModel camera,
                          perception::RigidTransform base_from_camera);
    /**
     * @brief Report the observation source of the calibrated camera.
     * @return RGB-D.
     */
    perception::SensorKind sensor() const override {return perception::SensorKind::kRgbd;}
    /**
     * @brief Project a target into the depth image and check measured
     * occlusion.
     * @param[in] viewpoint Candidate robot base pose.
     * @param[in] unit Coverage requirement and target position.
     * @param[in] map Immutable measured occupancy snapshot.
     * @param[in] quality Source reliability multipliers.
     * @return RGB-D quality contribution when the target is visible.
     */
    std::optional<CoverageContribution> Predict(const Pose2d& viewpoint, const CoverageUnit& unit,
        const MapReadView& map, const ObservationQuality& quality) const override;
private:
    // Calibrated depth intrinsics and valid range.
    perception::CameraModel camera_;

    // Optical-frame installation transform in the robot base frame.
    perception::RigidTransform base_from_camera_;
};
}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
