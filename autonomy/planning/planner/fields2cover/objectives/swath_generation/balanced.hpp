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
 * @file balanced.hpp
 * @brief Coverage and travel objective for selecting parallel strip headings.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FIELDS2COVER_OBJECTIVES_SWATH_GENERATION_BALANCED_HPP_
#define AUTONOMY_PLANNING_PLANNER_FIELDS2COVER_OBJECTIVES_SWATH_GENERATION_BALANCED_HPP_

#include "autonomy/planning/planner/fields2cover/objectives/swath_generation/swath_generation_objective.hpp"

namespace autonomy::planning::planner::fields2cover::obj {

/**
 * @brief Minimize missed area and estimated work, transit and turning effort.
 *
 * Distances are normalized by the ideal straight sweep length (area / spacing).
 * For the generation order, a two-state dynamic program minimizes straight
 * transfers over both directions of every strip. It does not test obstacles
 * or steering feasibility. Time is linear and extra storage is constant for
 * this transfer estimate.
 */
class Balanced final : public SGObjective {
 public:
  /// Set physical tool width in metres. Zero uses generated strip widths.
  explicit Balanced(double tool_width = 0.0) : tool_width_(tool_width) {}
  using SGObjective::ComputeCost;

  /**
   * @param[in] cell Target polygon with exclusions.
   * @param[in] swaths Candidate parallel strips in generation order.
   * @return Dimensionless cost, or infinity for empty or degenerate candidates.
   */
  double ComputeCost(const F2CCell& cell, const F2CSwaths& swaths) override;

 private:
  double tool_width_;
};

}  // namespace autonomy::planning::planner::fields2cover::obj

#endif  // AUTONOMY_PLANNING_PLANNER_FIELDS2COVER_OBJECTIVES_SWATH_GENERATION_BALANCED_HPP_
