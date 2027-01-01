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
 * @file field_coverage.hpp
 * @brief Measure the fraction of field area covered by swaths.
 *
 * Ported from Fields2Cover (BSD-3, Wageningen University).
 */

#include <utility>
#include <memory>
#include "autonomy/planning/planner/fields2cover/types.hpp"
#include "autonomy/planning/planner/fields2cover/objectives/swath_generation/swath_generation_objective.hpp"

namespace autonomy::planning::planner::fields2cover::obj {

// Works only if all the swaths have same width
/**
 * @class autonomy::planning::planner::fields2cover::obj::FieldCoverage
 * @brief SG objective function as the percentage of the field covered.
 */
class FieldCoverage : public SGObjective {
 public:
  using SGObjective::ComputeCost;

  /**
   * @brief Measure unique coverage and optional extra passes in one union.
   * @param[in] poly Target including exclusions.
   * @param[in] swaths Candidate centre lines.
   * @param[in] tool_width Physical width in metres, zero uses each strip width.
   * @param[out] repeated Optional extra swept area divided by target area.
   *                     A triple pass contributes two extra passes.
   * @return Fraction of target covered at least once.
   */
  static double Measure(const F2CCells& poly, const F2CSwaths& swaths,
                        double tool_width, double* repeated);
  double ComputeCost(const F2CCell& poly, const F2CSwaths& swaths) override;
  double ComputeCost(const F2CCells& poly, const F2CSwaths& swaths) override;

 public:
  bool IsMinimizing(void) const override;
};

}  // namespace autonomy::planning::planner::fields2cover::obj

