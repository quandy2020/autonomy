/* Copyright 2026 The Openbot Authors. */
/**
 * @file rolling_viewpoint_view.hpp
 * @brief Immutable geometry snapshot for concurrent clearance queries.
 */
#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <Eigen/Core>
#include "autonomy/planning/planner/tare_planner/viewpoint/viewpoint_field_query.hpp"
#include "autonomy/planning/planner/tare_planner/map_types.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Immutable field snapshot safe for concurrent sampling readers.
 */
struct RollingViewpointFieldView {
    // Coordinate-alignment identity of the source volume.
    std::uint64_t map_epoch = 0;

    // Geometry revision shared with the route map.
    std::uint64_t geometry_revision = 0;

    // Immutable field publication identity.
    std::uint64_t generation = 0;

    // Latest observation included in the source volume.
    double source_stamp = 0;

    // World frame shared by the source volume and queries.
    std::string frame_id;

    // Source-specific fused observation prefix.
    perception::ObservationCut observation_cut{};

    // World coordinates of the source lattice minimum corner.
    Eigen::Vector3d lattice_origin{0, 0, 0};

    // Full source lattice dimensions in voxels.
    Eigen::Vector3i source_dimensions{0, 0, 0};

    // Rolling window minimum expressed in source voxel indices.
    Eigen::Vector3i window_origin{0, 0, 0};

    // Rolling window dimensions in voxels.
    Eigen::Vector3i window_dimensions{0, 0, 0};

    // Isotropic voxel edge length in meters.
    double resolution = 0;

    /**
     * @brief Verify that this snapshot belongs to the requested route map.
     * @param[in] expected_epoch Required coordinate-alignment epoch.
     * @param[in] expected_geometry_revision Required map geometry revision.
     * @param[in] expected_frame Required world frame.
     * @return True if all three provenance values match.
     */
    bool Compatible(std::uint64_t expected_epoch,
                    std::uint64_t expected_geometry_revision,
                    std::string_view expected_frame) const noexcept;

    /**
     * @brief Check measured clearance above a floor certified by the route map.
     * The floor-support voxel itself is excluded from this clearance query.
     * @param[in] pose World-frame base pose of the candidate viewpoint.
     * @param[in] floor_height Certified world-frame floor height in meters.
     * @param[in] robot_radius Horizontal footprint radius in meters.
     * @param[in] robot_height Vertical body extent in meters.
     * @param[in] horizontal_margin Added horizontal clearance in meters.
     * @param[in] vertical_margin Added clearance above the body in meters.
     * @param[in] clearance_reserve Additional horizontal reserve in meters.
     * @return Measured eligibility and occupied or unknown voxel counts.
     */
    ViewpointFieldQuery CheckViewpoint(
        const Pose2d& pose, double floor_height, double robot_radius,
        double robot_height, double horizontal_margin, double vertical_margin,
        double clearance_reserve = 0) const noexcept;

private:
    struct Storage;

    // Immutable voxel state and prefix sums for this snapshot.
    std::shared_ptr<const Storage> storage;
    friend class RollingViewpointField;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
