/*
 * Based on TARE Planner by Chao Cao, distributed under BSD terms.
 * Native adaptation Copyright 2026 The Openbot Authors.
 */

/**
 * @file rolling_occupancy_grid.cpp
 * @brief Apply hit-first occupancy updates and trace measured free space.
 */
#include "autonomy/planning/planner/tare_planner/observation/rolling_occupancy_grid.hpp"

#include <algorithm>
#include <limits>

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

RollingOccupancyGrid::RollingOccupancyGrid(const Eigen::Vector3i& dimensions)
    : dimensions_(dimensions),
      grid_(dimensions),
      cells_(*RollingGrid::CellCount(dimensions), Cell::kUnknown) {}

void RollingOccupancyGrid::Roll(const Eigen::Vector3i& shift) {
    const auto entering = grid_.Entering(shift);
    grid_.Roll(shift);
    for (auto index : entering) {
        const int z = static_cast<int>(index % dimensions_.z());
        index /= dimensions_.z();
        const int y = static_cast<int>(index % dimensions_.y());
        const int x = static_cast<int>(index / dimensions_.y());
        cells_[*grid_.Slot({x, y, z})] = Cell::kUnknown;
    }
}

std::optional<RollingOccupancyGrid::Cell> RollingOccupancyGrid::At(
    const Eigen::Vector3i& index) const {
    const auto slot = grid_.Slot(index);
    if (!slot) {
        return std::nullopt;
    }
    return cells_[*slot];
}

void RollingOccupancyGrid::Update(const Eigen::Vector3i& origin,
                                  const std::vector<Eigen::Vector3i>& hits) {
    std::vector<std::size_t> slots;
    slots.reserve(hits.size());
    for (const auto& hit : hits) {
        if (const auto slot = grid_.Slot(hit)) {
            cells_[*slot] = Cell::kOccupied;
            slots.push_back(*slot);
        }
    }
    if (!grid_.Slot(origin)) {
        return;
    }
    std::sort(slots.begin(), slots.end());
    slots.erase(std::unique(slots.begin(), slots.end()), slots.end());
    for (const auto slot : slots) {
        Trace(origin, *grid_.LogicalIndex(slot));
    }
}

void RollingOccupancyGrid::Trace(const Eigen::Vector3i& origin,
                                 const Eigen::Vector3i& hit) {
    const Eigen::Vector3i delta = hit - origin;
    const double length_squared = delta.cast<double>().squaredNorm();
    Eigen::Vector3i step;
    Eigen::Vector3d increment;
    for (int axis = 0; axis < 3; ++axis) {
        step[axis] = (delta[axis] > 0) - (delta[axis] < 0);
        increment[axis] = step[axis] == 0
                              ? std::numeric_limits<double>::max()
                              : static_cast<double>(step[axis]) / delta[axis];
    }
    Eigen::Vector3d next_boundary = increment;
    Eigen::Vector3i cell = origin;
    while (const auto slot = grid_.Slot(cell)) {
        if (cells_[*slot] == Cell::kOccupied) {
            break;
        }
        cells_[*slot] = Cell::kFree;
        if ((cell - origin).cast<double>().squaredNorm() > length_squared) {
            break;
        }
        /*
         * TARE uses strict comparisons, so equal crossing times prefer z,
         * then y, then x.
         */
        const int axis = next_boundary.x() < next_boundary.y()
                             ? (next_boundary.x() < next_boundary.z() ? 0 : 2)
                             : (next_boundary.y() < next_boundary.z() ? 1 : 2);
        cell[axis] += step[axis];
        next_boundary[axis] += increment[axis];
    }
}

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
