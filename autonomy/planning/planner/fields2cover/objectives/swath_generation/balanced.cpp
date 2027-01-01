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
 * @file balanced.cpp
 * @brief Score coverage loss and travel effort for a candidate swath heading.
 */

#include "autonomy/planning/planner/fields2cover/objectives/swath_generation/balanced.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "autonomy/planning/planner/fields2cover/objectives/swath_generation/field_coverage.hpp"

namespace autonomy::planning::planner::fields2cover::obj {

double Balanced::ComputeCost(const F2CCell& cell, const F2CSwaths& swaths) {
  const double area = cell.Area();
  if (swaths.size() == 0 || !std::isfinite(area) || area <= 0.0) {
    return std::numeric_limits<double>::infinity();
  }
  const double spacing = swaths[0].GetWidth();
  if (!std::isfinite(spacing) || spacing <= 0.0) {
    return std::numeric_limits<double>::infinity();
  }
  double work = 0.0;
  // Each strip must leave through the opposite endpoint from its entry.
  // Retain the two possible exit costs without allocating a route table.
  double exit_at_start = 0.0;
  double exit_at_end = 0.0;
  for (size_t i = 0; i < swaths.size(); ++i) {
    const auto& strip = swaths[i];
    work += strip.Length();
    if (i == 0) {
      continue;
    }
    const auto& previous = swaths[i - 1];
    const auto from = previous.StartPoint();
    const auto to = previous.EndPoint();
    const auto start = strip.StartPoint();
    const auto end = strip.EndPoint();
    const double next_start = std::min(exit_at_start + from.Distance(end),
                                       exit_at_end + to.Distance(end));
    const double next_end = std::min(exit_at_start + from.Distance(start),
                                     exit_at_end + to.Distance(start));
    exit_at_start = next_start;
    exit_at_end = next_end;
  }
  const double transit = std::min(exit_at_start, exit_at_end);
  // Parallel rows at least one tool width apart cannot overlap in area.
  // Avoid clipping every single footprint in that common case.
  double repeated = 0.0;
  const double covered = std::clamp(
      FieldCoverage::Measure(F2CCells(cell), swaths, tool_width_,
                             tool_width_ > spacing ? &repeated : nullptr),
      0.0, 1.0);
  // Charge one extra spacing per manoeuvre, and twice the nominal work
  // distance for missed area to discourage shortcuts through narrow arms.
  const double turns = spacing * (swaths.size() - 1);
  return 2.0 * (1.0 - covered) + repeated + (work + transit + turns) * spacing / area;
}

}  // namespace autonomy::planning::planner::fields2cover::obj
