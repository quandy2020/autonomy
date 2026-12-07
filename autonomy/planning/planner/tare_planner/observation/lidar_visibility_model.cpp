/* Copyright 2026 The Openbot Authors. */

/**
 * @file lidar_visibility_model.cpp
 * @brief Check calibrated LiDAR support and measured ray occlusion.
 */
#include "autonomy/planning/planner/tare_planner/observation/lidar_visibility_model.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

#include "autonomy/planning/planner/tare_planner/observation/lidar_depth_buffer.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {
namespace {

// Coverage occlusion tolerance from the reference indoor configuration.
constexpr double kCoverageOcclusionToleranceM = 0.3;

}  // namespace

LidarVisibilityModel::LidarVisibilityModel(std::vector<perception::Vec3> directions,double tolerance,
    double min_range,double max_range,perception::RigidTransform extrinsic)
    :directions_(std::move(directions)),minimum_cosine_(std::cos(tolerance)),
     minimum_range_(min_range),maximum_range_(max_range),base_from_lidar_(extrinsic) {
    if(directions_.empty() || !std::isfinite(tolerance) || tolerance<=0 || tolerance>1.57 ||
       !std::isfinite(min_range) || !std::isfinite(max_range) || min_range<=0 || max_range<=min_range ||
       !extrinsic.Valid())throw std::invalid_argument("invalid lidar visibility calibration");
    for(const auto& direction:directions_)
        if(!direction.Finite() || std::abs(direction.Norm()-1)>1e-5)
            throw std::invalid_argument("lidar beam directions must be normalized");
}
std::optional<CoverageContribution> LidarVisibilityModel::Predict(
    const Pose2d& base, const CoverageUnit& unit, const MapReadView& map,
    const ObservationQuality& quality) const {
    return Prepare(base, 0, map, quality)(unit);
}

SensorVisibilityModel::PreparedPrediction LidarVisibilityModel::Prepare(
    const Pose2d& base, double floor_height, const MapReadView& map,
    const ObservationQuality& quality) const {
    const auto sensor_pose = WorldFromSensor(base, base_from_lidar_);
    const auto& volume = map.observed_volume;
    std::optional<LidarDepthBuffer> depth;
    if (volume && volume->voxels && volume->mapping_synchronized &&
        volume->map_epoch == map.map_epoch &&
        volume->geometry_revision == map.geometry_revision &&
        volume->frame_id == map.frame_id &&
        volume->origin.array().isFinite().all() &&
        (volume->dimensions.array() > 0).all() &&
        std::isfinite(volume->source_stamp) && volume->source_stamp >= 0 &&
        std::isfinite(volume->resolution * 2) && volume->resolution > 0 &&
        std::isfinite(floor_height)) {
        depth.emplace(volume->resolution);
        const Eigen::Vector3d sensor_origin{
            sensor_pose.translation.x, sensor_pose.translation.y,
            sensor_pose.translation.z + floor_height};
        const Eigen::Vector3d first_center =
            volume->origin - sensor_origin +
            Eigen::Vector3d::Constant(volume->resolution * .5);
        const double maximum_squared_range = maximum_range_ * maximum_range_;
        for (const auto& voxel : *volume->voxels) {
            if (voxel.state != perception::ObservedVoxelState::kOccupied ||
                (voxel.index.array() < 0).any() ||
                (voxel.index.array() >= volume->dimensions.array()).any()) {
                continue;
            }
            const Eigen::Vector3d offset =
                first_center + voxel.index.cast<double>() * volume->resolution;
            if (offset.squaredNorm() <= maximum_squared_range) {
                depth->AddReturn({offset.x(), offset.y(), offset.z()});
            }
        }
    }
    return [this, sensor_pose, &map, quality, depth = std::move(depth)](
               const CoverageUnit& unit) {
        return PredictFrom(sensor_pose, unit, map, quality,
                           depth ? &*depth : nullptr);
    };
}

std::optional<CoverageContribution> LidarVisibilityModel::PredictFrom(
    const perception::RigidTransform& sensor_pose, const CoverageUnit& unit,
    const MapReadView& map, const ObservationQuality& quality,
    const LidarDepthBuffer* depth) const {
    const auto offset = unit.center - sensor_pose.translation;
    const double range = offset.Norm();
    if (!std::isfinite(range) || range < minimum_range_ ||
        range > maximum_range_) {
        return {};
    }
    for (const auto& direction : directions_) {
        const auto world = sensor_pose.Rotate(direction);
        const double alignment =
            (world.x * offset.x + world.y * offset.y + world.z * offset.z) /
            range;
        if (!(alignment >= minimum_cosine_)) {
            continue;
        }
        if ((depth && !depth->Visible(offset, kCoverageOcclusionToleranceM)
                           .value_or(true)) ||
            !RayVisible(sensor_pose.translation, unit, map)) {
            return {};
        }
        const double weight = QualityWeight(unit, sensor_pose.translation,
                                            range, maximum_range_, quality);
        return weight > 0 ? std::optional<CoverageContribution>{
                                {unit.id, sensor(), weight}}
                          : std::nullopt;
    }
    return {};
}
}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
