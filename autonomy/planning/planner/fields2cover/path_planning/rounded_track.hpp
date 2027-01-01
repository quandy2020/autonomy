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
 * @file rounded_track.hpp
 * @brief Follow a detour while limiting corner cutting.
 */

#include <optional>
#include <vector>

#include "autonomy/planning/planner/fields2cover/path_planning/turning_base.hpp"

namespace autonomy::planning::planner::fields2cover::pp::detail {

/**
 * @brief Append straight legs and feasible rounded corners in travel order.
 * @param[in,out] path Destination path.
 * @param[in] poly Ordered track with at least two points.
 * @param[in] robot Motion limits and travel speeds.
 * @param[in,out] turn Planner used for candidate turns.
 * @param[in] cut_tolerance Maximum corner cut in meters.
 * @param[in] continuous Whether to use continuous-curvature radius limits.
 * @param[in] start_angle Optional entry heading in radians.
 * @param[in] end_angle Optional exit heading in radians.
 */
void AppendRoundedTrack(F2CPath& path, const std::vector<F2CPoint>& poly,
                        const F2CRobot& robot, TurningBase& turn,
                        double cut_tolerance, bool continuous,
                        const std::optional<double>& start_angle,
                        const std::optional<double>& end_angle);

}  // namespace autonomy::planning::planner::fields2cover::pp::detail
