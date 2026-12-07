/*
 * Copyright (c) 2021, Chao Cao.
 * Native adaptation Copyright 2026 The Openbot Authors.
 *
 * Based on TARE rolling_grid, distributed under BSD terms.
 */

/**
 * @file rolling_grid.cpp
 * @brief Map logical lattice indices to fixed circular storage slots.
 */
#include "autonomy/planning/planner/tare_planner/viewpoint/rolling_grid.hpp"

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <stdexcept>

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {
namespace {

int Wrap(std::int64_t index, int extent) {
    const auto remainder = index % extent;
    return static_cast<int>(remainder < 0 ? remainder + extent : remainder);
}

}  // namespace

RollingGrid::RollingGrid(const Eigen::Vector3i& dimensions)
    : dimensions_(dimensions), count_(CellCount(dimensions).value_or(0)) {
    if (count_ == 0) throw std::invalid_argument("invalid TARE rolling grid dimensions");
}

std::optional<std::size_t> RollingGrid::CellCount(const Eigen::Vector3i& dimensions) {
    std::size_t count = 1;
    for (int axis = 0; axis < 3; ++axis) {
        if (dimensions[axis] <= 0) return std::nullopt;
        const auto extent = static_cast<std::size_t>(dimensions[axis]);
        if (count > std::numeric_limits<std::size_t>::max() / extent) return std::nullopt;
        count *= extent;
    }
    return count;
}

std::size_t RollingGrid::LinearIndex(const Eigen::Vector3i& index,
                                     const Eigen::Vector3i& dimensions) {
    return (static_cast<std::size_t>(index.x()) * dimensions.y() + index.y()) *
               dimensions.z() + index.z();
}

void RollingGrid::Roll(const Eigen::Vector3i& shift) {
    for (int axis = 0; axis < 3; ++axis) {
        offset_[axis] = Wrap(static_cast<std::int64_t>(offset_[axis]) - shift[axis],
                             dimensions_[axis]);
    }
}

std::optional<std::size_t> RollingGrid::Slot(const Eigen::Vector3i& index) const {
    if ((index.array() < 0).any() || (index.array() >= dimensions_.array()).any()) {
        return std::nullopt;
    }
    Eigen::Vector3i physical;
    for (int axis = 0; axis < 3; ++axis) {
        physical[axis] = Wrap(static_cast<std::int64_t>(index[axis]) + offset_[axis],
                              dimensions_[axis]);
    }
    return LinearIndex(physical, dimensions_);
}

std::optional<Eigen::Vector3i> RollingGrid::LogicalIndex(std::size_t slot) const {
    if (slot >= count_) return std::nullopt;
    Eigen::Vector3i index;
    for (int axis = 2; axis >= 0; --axis) {
        const auto extent = static_cast<std::size_t>(dimensions_[axis]);
        const auto physical = static_cast<std::int64_t>(slot % extent);
        index[axis] = Wrap(physical - offset_[axis], dimensions_[axis]);
        slot /= extent;
    }
    return index;
}

std::vector<std::size_t> RollingGrid::Entering(const Eigen::Vector3i& shift) const {
    return Exposed(shift, true);
}

std::vector<std::size_t> RollingGrid::Leaving(const Eigen::Vector3i& shift) const {
    return Exposed(shift, false);
}

std::vector<std::size_t> RollingGrid::Exposed(const Eigen::Vector3i& shift,
                                              bool entering) const {
    Eigen::Vector3i widths;
    std::size_t overlap = 1;
    for (int axis = 0; axis < 3; ++axis) {
        const auto extent = static_cast<std::int64_t>(dimensions_[axis]);
        const auto displacement = std::clamp<std::int64_t>(shift[axis], -extent, extent);
        widths[axis] = static_cast<int>(entering ? displacement : -displacement);
        overlap *= static_cast<std::size_t>(extent - std::abs(displacement));
    }
    Eigen::Vector3i minimum = Eigen::Vector3i::Zero();
    Eigen::Vector3i maximum = dimensions_;
    std::vector<std::size_t> indices;
    indices.reserve(count_ - overlap);
    for (int axis = 0; axis < 3; ++axis) {
        const int signed_width = widths[axis];
        if (signed_width == 0) continue;

        Eigen::Vector3i slab_minimum = minimum;
        Eigen::Vector3i slab_maximum = maximum;
        if (signed_width > 0) {
            slab_maximum[axis] = static_cast<int>(signed_width);
            minimum[axis] = slab_maximum[axis];
        } else {
            slab_minimum[axis] = dimensions_[axis] + signed_width;
            maximum[axis] = slab_minimum[axis];
        }
        for (int x = slab_minimum.x(); x < slab_maximum.x(); ++x) {
            for (int y = slab_minimum.y(); y < slab_maximum.y(); ++y) {
                for (int z = slab_minimum.z(); z < slab_maximum.z(); ++z) {
                    indices.push_back(LinearIndex({x, y, z}, dimensions_));
                }
            }
        }
    }
    return indices;
}

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
