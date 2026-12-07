/*
 * Copyright (c) 2021, Chao Cao.
 * Native adaptation Copyright 2026 The Openbot Authors.
 *
 * Based on TARE rolling_grid, distributed under BSD terms.
 */

/**
 * @file rolling_grid.hpp
 * @brief Three-dimensional circular lattice indexing.
 */
#pragma once

#include <cstddef>
#include <optional>
#include <vector>

#include <Eigen/Core>

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Map logical voxel coordinates to stable circular storage slots.
 * @details Rolling changes the three-axis offset without copying voxel data.
 */
class RollingGrid {
public:
    /**
     * @brief Construct an identity mapping for a three-dimensional grid.
     * @param[in] dimensions Positive grid dimensions in cells, ordered X, Y, Z.
     * @throws std::invalid_argument If the dimensions are nonpositive or their product overflows.
     */
    explicit RollingGrid(const Eigen::Vector3i& dimensions);

    /**
     * @brief Shift retained cells and update the circular mapping.
     * @param[in] shift Signed displacement in cells. A retained cell moves from old
     *                  logical index @p i to @p i + shift.
     */
    void Roll(const Eigen::Vector3i& shift);

    /**
     * @brief Resolve a logical coordinate in the current window to a storage slot.
     * @param[in] index Logical cell coordinate.
     * @return Flat storage slot, or std::nullopt when the coordinate is out of range.
     */
    std::optional<std::size_t> Slot(const Eigen::Vector3i& index) const;

    /**
     * @brief Invert the current circular mapping.
     * @param[in] slot Flat storage slot.
     * @return Logical cell coordinate, or std::nullopt when the slot is out of range.
     */
    std::optional<Eigen::Vector3i> LogicalIndex(std::size_t slot) const;

    /**
     * @brief Find newly exposed logical cells for a prospective roll.
     * @param[in] shift Signed displacement matching Roll().
     * @return Unique flat logical indices in the new window.
     */
    std::vector<std::size_t> Entering(const Eigen::Vector3i& shift) const;

    /**
     * @brief Find logical cells leaving the current window.
     * @param[in] shift Signed displacement matching Roll().
     * @return Unique flat logical indices in the old window.
     */
    std::vector<std::size_t> Leaving(const Eigen::Vector3i& shift) const;

    /**
     * @brief Compute the number of cells without overflowing.
     * @param[in] dimensions Lattice extents in cells.
     * @return Product of positive extents, or std::nullopt for invalid extents.
     */
    static std::optional<std::size_t> CellCount(const Eigen::Vector3i& dimensions);

    /**
     * @brief Flatten a validated logical coordinate in Z-contiguous order.
     * @param[in] index Coordinate previously checked against the extents.
     * @param[in] dimensions Positive extents with a representable cell count.
     * @return Flat logical index before circular offset is applied.
     */
    static std::size_t LinearIndex(const Eigen::Vector3i& index,
                                   const Eigen::Vector3i& dimensions);

private:
    /**
     * @brief Enumerate nonoverlapping exposed slabs of a rolled window.
     * @param[in] shift Signed displacement in cells.
     * @param[in] entering True to enumerate the new window instead of the old one.
     * @return Flat logical indices of the exposed cells.
     */
    std::vector<std::size_t> Exposed(const Eigen::Vector3i& shift, bool entering) const;

    // Fixed X, Y and Z extents, in cells.
    Eigen::Vector3i dimensions_;

    // Logical origin expressed in circular storage coordinates.
    Eigen::Vector3i offset_ = Eigen::Vector3i::Zero();

    // Total slots in the fixed storage lattice.
    std::size_t count_;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
