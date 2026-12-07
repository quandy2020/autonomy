/* Copyright 2026 The Openbot Authors. */

/**
 * @file sensor_visibility_model.hpp
 * @brief Interface and shared operations for coverage visibility prediction.
 */
#pragma once
#include <functional>
#include <optional>
#include "autonomy/planning/planner/tare_planner/coverage/coverage_state.hpp"
#include "autonomy/planning/planner/tare_planner/map_types.hpp"

#include "autonomy/planning/planner/tare_planner/observation/observation_quality.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Define the common interface for sensor-specific coverage prediction.
 */
class SensorVisibilityModel {
public:
    using PreparedPrediction =
        std::function<std::optional<CoverageContribution>(const CoverageUnit&)>;

    virtual ~SensorVisibilityModel() = default;
    /**
     * @brief Identify the source used by this visibility predictor.
     * @return The predictor’s sensor category.
     */
    virtual perception::SensorKind sensor() const = 0;
    /**
     * @brief Estimate raw quality for one coverage requirement without mutating
     * the map or ledger.
     * @param[in] viewpoint Candidate base pose in the world frame.
     * @param[in] unit Coverage requirement to observe.
     * @param[in] map Immutable measured occupancy snapshot.
     * @param[in] quality Multipliers for observation reliability.
     * @return Predicted contribution, or an empty result for an unobservable
     * target.
     */
    virtual std::optional<CoverageContribution> Predict(const Pose2d& viewpoint,
        const CoverageUnit& unit, const MapReadView& map, const ObservationQuality& quality) const = 0;

    /**
     * @brief Prepare reusable prediction state for all targets at one viewpoint.
     * @param[in] viewpoint Candidate base pose in the world frame.
     * @param[in] floor_height World-frame height of the candidate base datum.
     * @param[in] map Immutable map snapshot that outlives the returned callback.
     * @param[in] quality Observation reliability multipliers.
     * @return Callback consuming floor-relative coverage units, or an empty
     *     callback to use the ordinary per-target predictor. A prepared
     *     callback also borrows its sensor model.
     */
    virtual PreparedPrediction Prepare(
        [[maybe_unused]] const Pose2d& viewpoint,
        [[maybe_unused]] double floor_height,
        [[maybe_unused]] const MapReadView& map,
        [[maybe_unused]] const ObservationQuality& quality) const {
        return {};
    }
};
/**
 * @brief Compose base yaw and installation extrinsics.
 * @param[in] base Base pose in the world frame.
 * @param[in] base_from_sensor Rigid transform from sensor coordinates to the
 *     base frame.
 * @return World-from-sensor transform.
 */
perception::RigidTransform WorldFromSensor(const Pose2d& base, const perception::RigidTransform& base_from_sensor);
/**
 * @brief Walk a conservative planar supercover from the sensor to the target.
 * @param[in] origin Sensor origin in the world frame.
 * @param[in] target Coverage requirement with endpoint occupancy semantics.
 * @param[in] map Immutable planar occupancy view.
 * @return True if the ray satisfies measured visibility constraints.
 */
bool RayVisible(const perception::Vec3& origin, const CoverageUnit& target, const MapReadView& map);
/**
 * @brief Combine range, incidence and source quality into one predicted weight.
 * @param[in] unit Target geometry and optional surface normal.
 * @param[in] origin Sensor origin in the world frame.
 * @param[in] range Measured distance to the target in meters.
 * @param[in] maximum_range Usable sensor range in meters.
 * @param[in] quality Independent reliability multipliers.
 * @return Predicted quality, or zero for unsupported input.
 */
double QualityWeight(const CoverageUnit& unit,const perception::Vec3& origin,
                     double range, double maximum_range, const ObservationQuality& quality);
}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
