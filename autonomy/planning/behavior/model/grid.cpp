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
 * @file grid.cpp
 * @brief Two-stage swept-disc occupancy and clearance queries on immutable
 *        occupancy grids and Costmap2D buffers (implementation).
 */

#include "autonomy/planning/behavior/model/grid.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "autonomy/common/math/box2d.hpp"
#include "autonomy/common/math/line_segment2d.hpp"
#include "autonomy/common/math/vec2d.hpp"

namespace autonomy::planning::behavior::detail {

bool Grid::Update(std::shared_ptr<const Message> map) {
    if (!map)
        return false;
    if (map_ == map)
        return true;
    const auto& m = map->info();
    const auto& q = m.origin().orientation();
    const auto& origin = m.origin().position();
    const std::size_t w = m.width(), h = m.height();
    if (!w || !h || w * h != static_cast<std::size_t>(map->data_size()) ||
        !std::isfinite(origin.x()) || !std::isfinite(origin.y()) ||
        !(m.resolution() > 0) || !std::isfinite(m.resolution()) || q.x() != 0 ||
        q.y() != 0 || !std::isfinite(q.w()) || !std::isfinite(q.z()) ||
        std::abs(std::hypot(q.z(), q.w()) - 1) > 1e-5)
        return false;
    const double yaw = 2 * std::atan2(q.z(), q.w());
    width_ = w;
    height_ = h;
    resolution_ = m.resolution();
    origin_x_ = origin.x();
    origin_y_ = origin.y();
    cosine_ = std::cos(yaw);
    sine_ = std::sin(yaw);
    blocked_.resize(w * h);
    sums_.assign((w + 1) * (h + 1), 0);
    for (std::size_t y = 0; y < h; ++y) {
        unsigned row = 0;
        const std::size_t row_off = y * w;
        for (std::size_t x = 0; x < w; ++x) {
            const auto cell = map->data(row_off + x);
            const std::uint8_t occ = (cell < 0 || cell >= 50) ? 1u : 0u;
            blocked_[row_off + x] = occ;
            row += occ;
            sums_[(y + 1) * (w + 1) + x + 1] = row + sums_[y * (w + 1) + x + 1];
        }
    }
    map_ = std::move(map);
    return true;
}

bool Grid::UpdateFromCostmap(const unsigned char* data, std::size_t width,
                             std::size_t height, double resolution,
                             double origin_x, double origin_y,
                             unsigned char lethal_threshold) {
    if (!data || !width || !height || !(resolution > 0.0) ||
        !std::isfinite(resolution) || !std::isfinite(origin_x) ||
        !std::isfinite(origin_y))
        return false;
    map_.reset();
    width_ = width;
    height_ = height;
    resolution_ = resolution;
    origin_x_ = origin_x;
    origin_y_ = origin_y;
    cosine_ = 1.0;
    sine_ = 0.0;
    blocked_.resize(width * height);
    sums_.assign((width + 1) * (height + 1), 0);
    for (std::size_t y = 0; y < height; ++y) {
        unsigned row = 0;
        const std::size_t row_off = y * width;
        for (std::size_t x = 0; x < width; ++x) {
            const std::uint8_t occ =
                data[row_off + x] >= lethal_threshold ? 1u : 0u;
            blocked_[row_off + x] = occ;
            row += occ;
            sums_[(y + 1) * (width + 1) + x + 1] =
                row + sums_[y * (width + 1) + x + 1];
        }
    }
    return true;
}

bool Grid::Free(const Point& a, const Point& b, double radius) const {
    if (blocked_.empty() || !(radius >= 0.0))
        return false;
    const double inv_r = 1.0 / resolution_;
    const double ax =
        (cosine_ * (a.x() - origin_x_) + sine_ * (a.y() - origin_y_)) * inv_r;
    const double ay =
        (cosine_ * (a.y() - origin_y_) - sine_ * (a.x() - origin_x_)) * inv_r;
    const double bx =
        (cosine_ * (b.x() - origin_x_) + sine_ * (b.y() - origin_y_)) * inv_r;
    const double by =
        (cosine_ * (b.y() - origin_y_) - sine_ * (b.x() - origin_x_)) * inv_r;
    const double rc = radius * inv_r;
    const double left = std::min(ax, bx) - rc;
    const double right = std::max(ax, bx) + rc;
    const double bottom = std::min(ay, by) - rc;
    const double top = std::max(ay, by) + rc;
    if (!(left > 0 && bottom > 0 && right < width_ && top < height_))
        return false;
    const std::size_t stride = width_ + 1;
    const std::size_t x0 = static_cast<std::size_t>(std::ceil(left)) - 1;
    const std::size_t x1 = static_cast<std::size_t>(std::floor(right)) + 1;
    const std::size_t y0 = static_cast<std::size_t>(std::ceil(bottom)) - 1;
    const std::size_t y1 = static_cast<std::size_t>(std::floor(top)) + 1;
    // Stage 1: O(1) summed-area AABB fast path.
    if (sums_[y1 * stride + x1] - sums_[y1 * stride + x0] ==
        sums_[y0 * stride + x1] - sums_[y0 * stride + x0]) {
        return true;
    }
    // Stage 2: Exact swept-disc narrow-phase reusing common::math::Box2d and
    // LineSegment2d over blocked cells in the AABB.
    using autonomy::common::math::Box2d;
    using autonomy::common::math::LineSegment2d;
    using autonomy::common::math::Vec2d;
    const LineSegment2d segment(Vec2d(ax, ay), Vec2d(bx, by));
    for (std::size_t cy = y0; cy < y1; ++cy) {
        const std::size_t row_offset = cy * width_;
        for (std::size_t cx = x0; cx < x1; ++cx) {
            if (!blocked_[row_offset + cx])
                continue;
            const Box2d cell_box(Vec2d(static_cast<double>(cx) + 0.5,
                                       static_cast<double>(cy) + 0.5),
                                 0.0, 1.0, 1.0);
            if (cell_box.DistanceTo(segment) <= rc)
                return false;
        }
    }
    return true;
}

double Grid::Clearance(const Point& point, double max_range,
                       Eigen::Vector2d& gradient) const {
    gradient.setZero();
    if (blocked_.empty() || !(max_range > 0.0))
        return 0.0;
    const double inv_r = 1.0 / resolution_;
    const double px =
        (cosine_ * (point.x() - origin_x_) + sine_ * (point.y() - origin_y_)) *
        inv_r;
    const double py =
        (cosine_ * (point.y() - origin_y_) - sine_ * (point.x() - origin_x_)) *
        inv_r;
    if (!(px > 0.0 && py > 0.0 && px < width_ && py < height_))
        return 0.0;
    const double rc = max_range * inv_r;
    const std::size_t x0 =
        static_cast<std::size_t>(std::max(0.0, std::floor(px - rc)));
    const std::size_t x1 = static_cast<std::size_t>(
        std::min(static_cast<double>(width_), std::ceil(px + rc)));
    const std::size_t y0 =
        static_cast<std::size_t>(std::max(0.0, std::floor(py - rc)));
    const std::size_t y1 = static_cast<std::size_t>(
        std::min(static_cast<double>(height_), std::ceil(py + rc)));
    const std::size_t stride = width_ + 1;
    // O(1) summed-area fast path when no blocked cell lies within max_range.
    if (sums_[y1 * stride + x1] - sums_[y1 * stride + x0] ==
        sums_[y0 * stride + x1] - sums_[y0 * stride + x0]) {
        return max_range;
    }
    using autonomy::common::math::Box2d;
    using autonomy::common::math::Vec2d;
    const Vec2d query(px, py);
    double best_cells = rc;
    double gx = 0.0, gy = 0.0;
    for (std::size_t cy = y0; cy < y1; ++cy) {
        const std::size_t row_offset = cy * width_;
        for (std::size_t cx = x0; cx < x1; ++cx) {
            if (!blocked_[row_offset + cx])
                continue;
            const double center_x = static_cast<double>(cx) + 0.5;
            const double center_y = static_cast<double>(cy) + 0.5;
            const Box2d cell_box(Vec2d(center_x, center_y), 0.0, 1.0, 1.0);
            const double dist = cell_box.DistanceTo(query);
            if (dist < best_cells) {
                best_cells = dist;
                gx = px - center_x;
                gy = py - center_y;
            }
        }
    }
    const double norm = std::hypot(gx, gy);
    if (norm > 1e-9) {
        // Rotate gradient back from map-grid frame into world planning frame.
        const double ux = gx / norm;
        const double uy = gy / norm;
        gradient << cosine_ * ux - sine_ * uy, sine_ * ux + cosine_ * uy;
    }
    return best_cells * resolution_;
}

}  // namespace autonomy::planning::behavior::detail
