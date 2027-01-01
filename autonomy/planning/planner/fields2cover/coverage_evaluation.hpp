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

#pragma once

/**
 * @file coverage_evaluation.hpp
 * @brief Estimate incremental coverage and measure the final swept area.
 */

#include <cstddef>
#include <vector>

#include "autonomy/planning/planner/fields2cover/types.hpp"

namespace autonomy::planning::planner::fields2cover {

/**
 * @brief Incremental centre-sampled estimate for one append-only work trace.
 *
 * Only cells inside a new sweep are classified. Each cell is tested against
 * the target at most once, including holes. Use EvaluateCoverage for final
 * reporting, since small features can fall between cell centres.
 */
class CoverageGrid
{
public:
    /**
     * @param[in] target Nonempty cleaning area in Cartesian metres.
     * @param[in] tool_width Positive physical sweep width in metres.
     * @throws std::invalid_argument for invalid width or bounds.
     */
    CoverageGrid(const F2CCells& target, double tool_width);

    /// Incorporate one flat-ended work observation. Replays are idempotent.
    void Observe(const F2CPathState& state);

    /// Estimated unique swept area in square metres.
    double CoveredArea() const {
        return covered_ * resolution_ * resolution_;
    }

    /// Actual cell size in metres after applying the memory budget.
    double Resolution() const {
        return resolution_;
    }

private:
    F2CCells target_;
    double half_width_;
    double origin_x_;
    double origin_y_;
    double resolution_;
    int columns_;
    int rows_;
    std::vector<unsigned char> visited_;
    size_t covered_{0};
};

/**
 * @brief Flat-ended tool sweep clipped to the original cleaning target.
 *
 * Areas are in square metres. Unreachable patches remain in the denominator.
 */
struct CoverageReport {
    double target_area{0.0};
    double covered_area{0.0};
    double coverage_ratio{0.0};
    F2CCells uncovered;
};

/**
 * @brief Measure work segments without counting travel or repeated passes
 * twice.
 * @param[in] target Cleanable polygons after applying exclusion zones.
 * @param[in] path Planned or executed states tagged with tool activity.
 * @param[in] tool_width Physical cleaning width in metres, independent of
 * spacing.
 * @return Coverage of the supplied path only. Empty targets have ratio zero.
 * @throws std::invalid_argument If the tool width is nonpositive or nonfinite.
 */
CoverageReport EvaluateCoverage(const F2CCells& target, const F2CPath& path,
                                double tool_width);

}  // namespace autonomy::planning::planner::fields2cover
