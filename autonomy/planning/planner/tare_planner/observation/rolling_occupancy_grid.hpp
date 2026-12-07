/*
 * Based on TARE Planner by Chao Cao, distributed under BSD terms.
 * Native adaptation Copyright 2026 The Openbot Authors.
 */

/**
 * @file rolling_occupancy_grid.hpp
 * @brief Planner-local rolling lattice of unknown, free and occupied cells.
 */
#pragma once

#include <optional>
#include <vector>

#include "autonomy/planning/planner/tare_planner/viewpoint/rolling_grid.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Maintain TARE's planner-local three-state occupancy lattice.
 */
class RollingOccupancyGrid {
public:
    enum class Cell { kUnknown, kFree, kOccupied };

    /**
     * @brief Allocate a fixed window initialized to unknown.
     * @param[in] dimensions Positive lengths in cells along x, y and z.
     */
    explicit RollingOccupancyGrid(const Eigen::Vector3i& dimensions);

    /**
     * @brief Move retained logical cells and clear newly exposed slots.
     * @param[in] shift Displacement from old to new logical coordinates.
     */
    void Roll(const Eigen::Vector3i& shift);

    /**
     * @brief Register all hits before tracing free space towards them.
     * @param[in] origin Scanner cell in the current window.
     * @param[in] hits Occupied return cells in the current logical coordinates.
     *                 Out-of-window hits are ignored.
     * @details An out-of-window origin disables ray tracing. In-window hits
     *          are still registered, matching TARE's two update phases.
     */
    void Update(const Eigen::Vector3i& origin,
                const std::vector<Eigen::Vector3i>& hits);

    /**
     * @brief Read occupancy from the current window.
     * @param[in] index Logical cell coordinates.
     * @return Current cell state, or nullopt outside the window.
     */
    std::optional<Cell> At(const Eigen::Vector3i& index) const;

private:
    /**
     * @brief Mark cells as free along one ray until the first occupied cell.
     * @param[in] origin Valid scanner cell.
     * @param[in] hit Valid occupied return cell.
     */
    void Trace(const Eigen::Vector3i& origin, const Eigen::Vector3i& hit);

    // Fixed x, y and z dimensions in cells.
    Eigen::Vector3i dimensions_;

    // Logical-to-physical mapping shared by rolling and ray tracing.
    RollingGrid grid_;

    // Occupancy by physical slot.
    std::vector<Cell> cells_;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
