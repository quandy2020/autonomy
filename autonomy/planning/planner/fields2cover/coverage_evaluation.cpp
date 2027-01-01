/*
 * Copyright 2026 Autodriver contributors duyongquan (quandy2020@126.com)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @file coverage_evaluation.cpp
 * @brief Estimate incremental coverage and measure the final swept area.
 */

#include "autonomy/planning/planner/fields2cover/coverage_evaluation.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace autonomy::planning::planner::fields2cover {

CoverageGrid::CoverageGrid(const F2CCells& target, double tool_width)
    : target_(target), half_width_(0.5 * tool_width) {
    if (target.IsEmpty() || !std::isfinite(tool_width) || half_width_ <= 0.0) {
        throw std::invalid_argument(
            "Invalid coverage grid target or tool width");
    }
    const auto bounds = target.GetEnvelope();
    origin_x_ = bounds.MinX;
    origin_y_ = bounds.MinY;
    const double width = bounds.Width();
    const double height = bounds.Height();
    if (!std::isfinite(width) || !std::isfinite(height) || width <= 0.0 ||
        height <= 0.0) {
        throw std::invalid_argument("Invalid coverage grid bounds");
    }
    // At most 4096 x 4096 bytes, even for sparse, large maps.
    constexpr int kMaxSide = 4096;
    resolution_ = std::max({0.05, width / kMaxSide, height / kMaxSide});
    columns_ = static_cast<int>(std::ceil(width / resolution_));
    rows_ = static_cast<int>(std::ceil(height / resolution_));
    visited_.resize(columns_ * rows_);
}

void CoverageGrid::Observe(const F2CPathState& state) {
    if (!types::IsWorkSection(state.type) || !std::isfinite(state.len) ||
        state.len <= 0.0 || !std::isfinite(state.angle)) {
        return;
    }
    const double x = state.point.GetX();
    const double y = state.point.GetY();
    const auto end = state.AtEnd();
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(end.GetX()) ||
        !std::isfinite(end.GetY())) {
        return;
    }
    const double dx = (end.GetX() - x) / state.len;
    const double dy = (end.GetY() - y) / state.len;
    const auto index = [this](double offset, int limit) {
        return static_cast<int>(std::clamp(offset / resolution_, 0.0,
                                           static_cast<double>(limit - 1)));
    };
    const double margin_x = half_width_ * std::abs(dy);
    const double margin_y = half_width_ * std::abs(dx);
    const int left =
        index(std::min(x, end.GetX()) - margin_x - origin_x_, columns_);
    const int right =
        index(std::max(x, end.GetX()) + margin_x - origin_x_, columns_);
    const int bottom =
        index(std::min(y, end.GetY()) - margin_y - origin_y_, rows_);
    const int top =
        index(std::max(y, end.GetY()) + margin_y - origin_y_, rows_);
    for (int row = bottom; row <= top; ++row) {
        const double cy = origin_y_ + (row + 0.5) * resolution_;
        for (int column = left; column <= right; ++column) {
            auto& visited = visited_[row * columns_ + column];
            if (visited)
                continue;
            const double cx = origin_x_ + (column + 0.5) * resolution_;
            const double along = (cx - x) * dx + (cy - y) * dy;
            const double lateral = (cy - y) * dx - (cx - x) * dy;
            if (along < 0.0 || along >= state.len || lateral < -half_width_ ||
                lateral >= half_width_) {
                continue;
            }
            if (target_.IsPointIn(F2CPoint(cx, cy)))
                ++covered_;
            visited = 1;
        }
    }
}

CoverageReport EvaluateCoverage(const F2CCells& target, const F2CPath& path,
                                double tool_width) {
    if (!std::isfinite(tool_width) || tool_width <= 0.0) {
        throw std::invalid_argument("Tool width must be finite and positive");
    }
    CoverageReport report;
    report.target_area = target.Area();
    report.uncovered = target;
    if (report.target_area <= 0.0) {
        return report;
    }
    for (size_t i = 0; i < path.size() && !report.uncovered.IsEmpty(); ++i) {
        const auto& state = path[i];
        if (state.len <= 0.0 || !types::IsWorkSection(state.type)) {
            continue;
        }
        // Collapse sampled straight runs before expensive polygon operations.
        auto end = state.AtEnd();
        while (i + 1 < path.size()) {
            const auto& next = path[i + 1];
            if (next.type != state.type || next.dir != state.dir ||
                std::abs(next.angle - state.angle) > 1e-10 ||
                end.Distance(next.point) > 1e-8) {
                break;
            }
            end = next.AtEnd();
            ++i;
        }
        const auto sweep =
            F2CCells::buffer(F2CLineString(state.point, end), 0.5 * tool_width);
        report.uncovered = report.uncovered.difference(sweep);
    }
    report.covered_area = std::clamp(
        report.target_area - report.uncovered.Area(), 0.0, report.target_area);
    report.coverage_ratio = report.covered_area / report.target_area;
    return report;
}

}  // namespace autonomy::planning::planner::fields2cover
