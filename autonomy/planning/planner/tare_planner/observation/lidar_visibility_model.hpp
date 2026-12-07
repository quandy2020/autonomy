/* Copyright 2026 The Openbot Authors. */

/**
 * @file lidar_visibility_model.hpp
 * @brief Calibrated LiDAR visibility prediction for coverage targets.
 */
#pragma once

#include <vector>

#include "autonomy/planning/planner/tare_planner/observation/sensor_visibility_model.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

class LidarDepthBuffer;
/**
 * @brief Predict coverage from calibrated LiDAR beam support.
 */
class LidarVisibilityModel final : public SensorVisibilityModel {
public:
    /**
     * @brief Validate beam directions and usable sensor range.
     * @param[in] directions Unit beam vectors expressed in the LiDAR frame.
     * @param[in] angular_tolerance Angular deviation allowed from a calibrated
     *     beam, in radians.
     * @param[in] min_range Minimum usable range in meters.
     * @param[in] max_range Maximum usable range in meters.
     * @param[in] base_from_lidar Installation transform in the robot base frame.
     * @throws std::invalid_argument If calibration or range bounds are invalid.
     */
    LidarVisibilityModel(std::vector<perception::Vec3> directions,
                         double angular_tolerance, double min_range,
                         double max_range,
                         perception::RigidTransform base_from_lidar = {});
    /**
     * @brief Report the observation source of the calibrated beams.
     * @return LiDAR.
     */
    perception::SensorKind sensor() const override {return perception::SensorKind::kLidar;}
    /**
     * @brief Check beam alignment, usable range and measured occlusion.
     * @param[in] viewpoint Candidate robot base pose.
     * @param[in] unit Coverage requirement and target position.
     * @param[in] map Immutable measured occupancy snapshot.
     * @param[in] quality Source reliability multipliers.
     * @return LiDAR quality contribution when the target is visible.
     */
    std::optional<CoverageContribution> Predict(const Pose2d& viewpoint, const CoverageUnit& unit,
        const MapReadView& map, const ObservationQuality& quality) const override;

    /**
     * @brief Build a TARE spherical buffer once for the candidate viewpoint.
     * @param[in] viewpoint Candidate base pose in the world frame.
     * @param[in] floor_height World-frame height of the candidate base datum.
     * @param[in] map Snapshot containing compatible measured occupied voxels.
     * @param[in] quality Observation reliability multipliers.
     * @return Predictor borrowing the map snapshot for the current evaluation.
     */
    PreparedPrediction Prepare(const Pose2d& viewpoint, double floor_height,
                               const MapReadView& map,
                               const ObservationQuality& quality) const override;

private:
    /**
     * @brief Evaluate beam support and occlusion using a prepared sensor origin.
     * @param[in] sensor_pose Floor-relative installation pose for this candidate.
     * @param[in] unit Coverage requirement with candidate floor height removed.
     * @param[in] map Immutable measured occupancy snapshot.
     * @param[in] quality Observation reliability multipliers.
     * @param[in] depth Optional TARE occlusion buffer.
     * @return Predicted LiDAR contribution, if the target passes visibility.
     */
    std::optional<CoverageContribution> PredictFrom(
        const perception::RigidTransform& sensor_pose, const CoverageUnit& unit,
        const MapReadView& map, const ObservationQuality& quality,
        const LidarDepthBuffer* depth) const;

    // Unit beam directions in the LiDAR frame.
    std::vector<perception::Vec3> directions_;

    // Minimum beam alignment cosine accepted by the predictor.
    double minimum_cosine_;

    // Near bound of the usable range in meters.
    double minimum_range_;

    // Far bound of the usable range in meters.
    double maximum_range_;

    // LiDAR installation transform in the robot base frame.
    perception::RigidTransform base_from_lidar_;
};
}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
