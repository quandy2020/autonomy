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
 * @file gap_recovery.cpp
 * @brief Generate and orient recovery passes inside uncovered areas.
 */

#include "autonomy/planning/planner/fields2cover/gap_recovery.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "autonomy/planning/planner/fields2cover/objectives/swath_generation/field_coverage.hpp"
#include "autonomy/planning/planner/fields2cover/swath_generator/brute_force.hpp"

namespace autonomy::planning::planner::fields2cover {

F2CSwaths GenerateGapSwaths(const F2CCells& uncovered, const F2CCells& centers,
                            double tool_width, double min_gap_area) {
    if (!std::isfinite(tool_width) || tool_width <= 0.0 ||
        !std::isfinite(min_gap_area) || min_gap_area < 0.0) {
        throw std::invalid_argument("Invalid recovery width or area threshold");
    }
    F2CSwaths strips;
    if (uncovered.IsEmpty() || centers.IsEmpty()) {
        return strips;
    }
    const auto gaps = uncovered.intersection(centers);
    sg::BruteForce generator;
    for (const auto& gap : gaps) {
        if (gap.Area() < min_gap_area) {
            continue;
        }
        const auto bounds = gap.GetEnvelope();
        const double width = bounds.Width();
        const double height = bounds.Height();
        const double angle = width >= height ? 0.0 : 0.5 * M_PI;
        F2CSwaths best;
        if (std::min(width, height) <= tool_width) {
            const F2CPoint center(bounds.MinX + 0.5 * width,
                                  bounds.MinY + 0.5 * height);
            const auto line = F2CLineString::ThroughPoint(
                center, angle, bounds.MinSafeLength(), /*bidirectional=*/true);
            best.Append(gap.GetLinesInside(line), tool_width);
        } else {
            best = generator.GenerateSwaths(angle, tool_width, gap);
        }

        // Axis-aligned rectangles already have a long-axis pass. For concave
        // corners and rotated slivers, compare actual clipped footprints before
        // accepting a direction that could fragment one strip into many.
        if (gap.Area() < width * height * (1.0 - 1e-6)) {
            obj::FieldCoverage coverage;
            double best_ratio = coverage.ComputeCost(gap, best);
            const auto consider = [&](double heading) {
                auto candidate =
                    generator.GenerateSwaths(heading, tool_width, gap);
                if (!candidate.size())
                    return;
                const double ratio = coverage.ComputeCost(gap, candidate);
                if (ratio > best_ratio + 1e-6 ||
                    (std::abs(ratio - best_ratio) <= 1e-6 &&
                     candidate.size() < best.size())) {
                    best = std::move(candidate);
                    best_ratio = ratio;
                }
            };
            const auto ring = gap.GetExteriorRing();
            double longest = 0.0;
            double heading = angle;
            for (size_t i = 1; i < ring.size(); ++i) {
                const double length = ring[i].Distance(ring[i - 1]);
                if (length > longest) {
                    longest = length;
                    heading = (ring[i] - ring[i - 1]).GetAngleFromPoint();
                }
            }
            if (std::abs(std::sin(2.0 * heading)) > 1e-6)
                consider(heading);
            if (best_ratio < 0.999)
                consider(angle + 0.5 * M_PI);
        }
        strips.Append(best);
    }
    return strips;
}

}  // namespace autonomy::planning::planner::fields2cover
