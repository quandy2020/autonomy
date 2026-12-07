/* Copyright 2026 The Openbot Authors. */
/**
 * @file rolling_viewpoint_view.cpp
 * @brief Measured three-dimensional clearance queries over an immutable field.
 */
#include "autonomy/planning/planner/tare_planner/viewpoint/rolling_viewpoint_view.hpp"

#include <cmath>

#include "autonomy/planning/planner/tare_planner/viewpoint/rolling_viewpoint_storage.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

bool RollingViewpointFieldView::Compatible(
    std::uint64_t expected_epoch, std::uint64_t expected_geometry_revision,
    std::string_view expected_frame) const noexcept {
    return map_epoch == expected_epoch &&
           geometry_revision == expected_geometry_revision &&
           frame_id == expected_frame;
}

ViewpointFieldQuery RollingViewpointFieldView::CheckViewpoint(
    const Pose2d& pose, double floor_height, double robot_radius,
    double robot_height, double horizontal_margin, double vertical_margin,
    double clearance_reserve) const noexcept {
    ViewpointFieldQuery result;
    if (!storage || !std::isfinite(pose.x) || !std::isfinite(pose.y) ||
        !std::isfinite(pose.yaw) || !std::isfinite(floor_height) ||
        !std::isfinite(robot_radius) || robot_radius < 0 ||
        !std::isfinite(robot_height) || robot_height <= 0 ||
        !std::isfinite(horizontal_margin) || horizontal_margin < 0 ||
        !std::isfinite(vertical_margin) || vertical_margin < 0 ||
        !std::isfinite(clearance_reserve) || clearance_reserve < 0 ||
        !std::isfinite(resolution) || resolution <= 0) {
        return result;
    }

    const double radius = robot_radius + horizontal_margin + clearance_reserve;
    const auto lower_index = [&](double coordinate, int axis) {
        return static_cast<int>(
            std::floor((coordinate - lattice_origin[axis]) / resolution));
    };
    const auto upper_index = [&](double coordinate, int axis) {
        return static_cast<int>(std::ceil((coordinate - lattice_origin[axis]) /
                                          resolution)) -
               1;
    };

    Eigen::Vector3i minimum{lower_index(pose.x - radius, 0),
                            lower_index(pose.y - radius, 1),
                            lower_index(floor_height, 2) + 1};
    Eigen::Vector3i maximum{
        upper_index(pose.x + radius, 0), upper_index(pose.y + radius, 1),
        upper_index(floor_height + robot_height + vertical_margin, 2)};
    if ((minimum.array() > maximum.array()).any()) {
        result.eligibility = ViewpointFieldEligibility::kEligible;
        return result;
    }

    if ((minimum.array() < window_origin.array()).any() ||
        (maximum.array() >= (window_origin + window_dimensions).array())
            .any() ||
        (minimum.array() < 0).any() ||
        (maximum.array() >= source_dimensions.array()).any()) {
        return result;
    }

    minimum -= window_origin;
    maximum -= window_origin;
    result.occupied_voxels =
        storage->Count(storage->occupied_prefix, minimum, maximum);
    result.unknown_voxels =
        storage->Count(storage->unknown_prefix, minimum, maximum);
    if (result.occupied_voxels > 0) {
        result.eligibility = ViewpointFieldEligibility::kOccupiedClearance;
    } else if (result.unknown_voxels > 0) {
        result.eligibility = ViewpointFieldEligibility::kUnknownClearance;
    } else {
        result.eligibility = ViewpointFieldEligibility::kEligible;
    }
    return result;
}

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
