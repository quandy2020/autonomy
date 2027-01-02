/*
 * Copyright 2025 The Openbot Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @file grid.hpp
 * @brief Two-stage swept-disc occupancy and clearance queries on immutable
 *        occupancy grids and Costmap2D byte buffers.
 */

#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include "automsgs/msgs/map_msgs/occupancy_grid.pb.h"
#include "autonomy/planning/behavior/prediction.hpp"

namespace autonomy::planning::behavior::detail {

/**
 * @class autonomy::planning::behavior::detail::Grid
 * @brief Summed-area table fast path with exact swept-disc narrow-phase checks
 *        reusing autonomy::common::math::Box2d and LineSegment2d.
 *
 * Supports both immutable automsgs::msgs::map_msgs::OccupancyGrid snapshots
 * and direct Costmap2D byte buffers (zero OccupancyGrid message conversion).
 */
class Grid final
{
public:
    using Message = automsgs::msgs::map_msgs::OccupancyGrid;

    /**
     * @brief Validate grid geometry and rebuild the summed-area table when the
     *        immutable map pointer changes.
     * @param[in] map Immutable occupancy grid snapshot.
     * @return True when @p map is valid and ready for queries.
     */
    bool Update(std::shared_ptr<const Message> map);

    /**
     * @brief Build the summed-area table directly from a raw Costmap2D byte
     *        buffer (e.g. Costmap2D::getCharMap()) without allocating an
     *        OccupancyGrid message.
     * @param[in] data Row-major costmap byte array of size @p width * @p height.
     * @param[in] width Number of cells along X (> 0).
     * @param[in] height Number of cells along Y (> 0).
     * @param[in] resolution Cell size in metres (> 0).
     * @param[in] origin_x World X coordinate of cell (0, 0) in metres.
     * @param[in] origin_y World Y coordinate of cell (0, 0) in metres.
     * @param[in] lethal_threshold Cost value at or above which cells are
     *                             treated as blocked (default: 253, covering
     *                             inscribed/lethal/unknown 255).
     * @return True when geometry and pointer are valid.
     */
    bool UpdateFromCostmap(const unsigned char* data, std::size_t width,
                           std::size_t height, double resolution,
                           double origin_x, double origin_y,
                           unsigned char lethal_threshold = 253);

    /**
     * @brief Test whether the swept disc from @p a to @p b is collision-free.
     *
     * Unknown cells, occupied cells, and out-of-bounds regions are treated as
     * blocked.
     * @param[in] a Segment start position in the map frame (m).
     * @param[in] b Segment end position in the map frame (m).
     * @param[in] radius Inflated robot footprint radius (m).
     * @return True if no blocked cell intersects the swept disc.
     */
    bool Free(const Point& a, const Point& b, double radius) const;

    /**
     * @brief Compute local static clearance and outward unit gradient within
     *        @p max_range metres of @p point (O(1) fast path when clear).
     * @param[in] point Query position in the map frame (m).
     * @param[in] max_range Search radius in metres (> 0).
     * @param[out] gradient Unit vector pointing away from the nearest blocked
     *                      cell in the world frame (zero when clear).
     * @return Distance in metres to the nearest blocked cell, capped at
     *         @p max_range (0 on contact or out of bounds).
     */
    double Clearance(const Point& point, double max_range,
                     Eigen::Vector2d& gradient) const;

private:
    std::shared_ptr<const Message> map_;
    std::vector<std::uint8_t> blocked_;
    std::vector<unsigned> sums_;
    std::size_t width_ = 0;
    std::size_t height_ = 0;
    double resolution_ = 0.0;
    double origin_x_ = 0.0;
    double origin_y_ = 0.0;
    double cosine_ = 1.0;
    double sine_ = 0.0;
};

}  // namespace autonomy::planning::behavior::detail
