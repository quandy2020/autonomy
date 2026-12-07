/* Copyright 2026 The Openbot Authors. */
/**
 * @file rolling_viewpoint_storage.hpp
 * @brief Voxel states and summed-volume tables shared by field updates and reads.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "autonomy/planning/planner/tare_planner/viewpoint/rolling_viewpoint_view.hpp"
#include "autonomy/planning/planner/tare_planner/viewpoint/viewpoint_voxel_state.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Private immutable geometry backing one rolling viewpoint snapshot.
 */
struct RollingViewpointFieldView::Storage {
    // Dimensions of the occupied and unknown state lattice.
    Eigen::Vector3i dimensions{0, 0, 0};

    // Per-voxel measured state in lattice order.
    std::vector<ViewpointVoxelState> states;

    // Summed-volume counts for occupied voxels.
    std::vector<std::uint32_t> occupied_prefix;

    // Summed-volume counts for unknown voxels.
    std::vector<std::uint32_t> unknown_prefix;

    /**
     * @brief Flatten a corner of the padded summed-volume lattice.
     * @param[in] x X coordinate in the padded lattice.
     * @param[in] y Y coordinate in the padded lattice.
     * @param[in] z Z coordinate in the padded lattice.
     * @return Linear prefix-table index.
     */
    std::size_t PrefixIndex(int x, int y, int z) const {
        return (static_cast<std::size_t>(x) * (dimensions.y() + 1) + y) *
                   (dimensions.z() + 1) +
               z;
    }

    /**
     * @brief Count one occupancy state within inclusive voxel bounds by
     * inclusion-exclusion.
     * @param[in] prefix Summed-volume table for the requested state.
     * @param[in] minimum Inclusive lower cell coordinates.
     * @param[in] maximum Inclusive upper cell coordinates.
     * @return Number of matching voxels in the requested box.
     */
    std::size_t Count(const std::vector<std::uint32_t>& prefix,
                      const Eigen::Vector3i& minimum,
                      const Eigen::Vector3i& maximum) const {
        const int x0 = minimum.x();
        const int y0 = minimum.y();
        const int z0 = minimum.z();
        const int x1 = maximum.x() + 1;
        const int y1 = maximum.y() + 1;
        const int z1 = maximum.z() + 1;
        const auto at = [&](int x, int y, int z) -> std::int64_t {
            return prefix[PrefixIndex(x, y, z)];
        };
        const std::int64_t count =
            at(x1, y1, z1) - at(x0, y1, z1) - at(x1, y0, z1) - at(x1, y1, z0) +
            at(x0, y0, z1) + at(x0, y1, z0) + at(x1, y0, z0) - at(x0, y0, z0);
        return static_cast<std::size_t>(count);
    }
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
