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
 * @file cleaning_plan.hpp
 * @brief Describe a cleaning route and its swath-to-path correspondence.
 */

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include "autonomy/planning/planner/fields2cover/coverage_evaluation.hpp"
#include "autonomy/planning/planner/fields2cover/types.hpp"

namespace autonomy::planning::planner::fields2cover {

/**
 * @brief State index span in CleaningPlan::path corresponding to one swath.
 */
struct SwathSpan {
    size_t swath_index{0};
    size_t start_state{0};
    size_t end_state{0};  // exclusive
};

/**
 * @brief Result returned by PlanCleaningTask / PlanResumeFromSwath.
 */
struct CleaningPlan {
    bool ok{false};
    std::string error;
    F2CCells navigable_area;
    F2CRoute route;
    F2CPath path;
    std::vector<SwathSpan> swath_spans;
    /// On resume this measures only the newly planned path.
    std::optional<CoverageReport> coverage;
    size_t supplemental_swaths{0};
};

}  // namespace autonomy::planning::planner::fields2cover
