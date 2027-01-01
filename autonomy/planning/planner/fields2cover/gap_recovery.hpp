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
 * @file gap_recovery.hpp
 * @brief Generate and orient recovery passes inside uncovered areas.
 */

#include "autonomy/planning/planner/fields2cover/types.hpp"

namespace autonomy::planning::planner::fields2cover {

/**
 * @brief Clip recovery strips to feasible robot-centre positions.
 * For nonrectangular patches, compare long-edge and crosswise alternatives
 * by covered area, preferring fewer strips when their coverage is equivalent.
 * @param[in] uncovered Remaining target polygons in map coordinates.
 * @param[in] centers Admissible robot centres after clearance and exclusions.
 * @param[in] tool_width Effective tool width in metres.
 * @param[in] min_gap_area Minimum clipped component area in square metres.
 * @return Unordered strips. Callers must validate approaches before execution.
 * @throws std::invalid_argument For invalid width or area thresholds.
 */
F2CSwaths GenerateGapSwaths(const F2CCells& uncovered, const F2CCells& centers,
                            double tool_width, double min_gap_area);

/**
 * @brief Try a recovery strip from its closer endpoint, then the other end.
 * @param[in,out] strip Keeps the last attempted orientation. Ties try the
 *                     original orientation first.
 * @param[in] cursor Last accepted position in the coverage frame.
 * @param[in] accept Validate and append the oriented strip. A rejected
 *                   approach must leave the current plan unchanged.
 * @return True as soon as an approach succeeds.
 */
template <typename Accept>
bool TryGapDirections(F2CSwath& strip, const F2CPoint& cursor,
                      const Accept& accept) {
    if (cursor.Distance(strip.EndPoint()) <
        cursor.Distance(strip.StartPoint())) {
        strip.Reverse();
    }
    if (accept(strip))
        return true;
    strip.Reverse();
    return accept(strip);
}

}  // namespace autonomy::planning::planner::fields2cover
