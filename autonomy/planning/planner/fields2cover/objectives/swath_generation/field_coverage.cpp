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
 * @file field_coverage.cpp
 * @brief Measure the fraction of field area covered by swaths.
 *
 * Ported from Fields2Cover (BSD-3, Wageningen University).
 */

#include <algorithm>
#include <vector>
#include "autonomy/planning/planner/fields2cover/objectives/swath_generation/field_coverage.hpp"

namespace autonomy::planning::planner::fields2cover::obj {

double FieldCoverage::ComputeCost(
    const F2CCell& poly, const F2CSwaths& swaths) {
  return ComputeCost(F2CCells(poly), swaths);
}

double FieldCoverage::ComputeCost(
    const F2CCells& poly, const F2CSwaths& swaths) {
  return Measure(poly, swaths, 0.0, nullptr);
}

double FieldCoverage::Measure(const F2CCells& poly, const F2CSwaths& swaths,
                              double tool_width, double* repeated) {
  if (repeated) *repeated = 0.0;
  if (swaths.size() == 0) {
    return 0.0;
  }

  // Overlay individual footprints in a local frame. A multi-line buffer can
  // discard components when rotated strips share almost coincident edges.
  // Use a balanced pairwise union tree to avoid O(S^2) vertex growth.
  const F2CPoint origin = swaths[0].StartPoint();
  const double angle = swaths[0].GetInAngle();
  const F2CPoint zero(0.0, 0.0);
  auto local_poly = zero.RotateFromPoint(-angle, poly - origin);
  std::vector<F2CCells> strips;
  strips.reserve(swaths.size());
  double swept = 0.0;
  for (const auto& swath : swaths) {
    auto line = zero.RotateFromPoint(-angle, swath.GetPath() - origin);
    const double width = tool_width > 0.0 ? tool_width : swath.GetWidth();
    strips.emplace_back(F2CCells::buffer(line, width / 2.0));
    if (repeated) swept += local_poly.GetCellsInside(strips.back()).Area();
  }
  while (strips.size() > 1) {
    std::vector<F2CCells> merged;
    merged.reserve((strips.size() + 1) / 2);
    for (size_t i = 0; i < strips.size(); i += 2) {
      if (i + 1 < strips.size()) {
        merged.emplace_back(strips[i].UnionOp(strips[i + 1]));
      } else {
        merged.emplace_back(std::move(strips[i]));
      }
    }
    strips = std::move(merged);
  }
  const double covered = local_poly.GetCellsInside(strips.front()).Area();
  const double area = local_poly.Area() + 1e-7;
  if (repeated) *repeated = std::max(0.0, swept - covered) / area;
  return covered / area;
}

bool FieldCoverage::IsMinimizing() const {
  return false;
}

}  // namespace autonomy::planning::planner::fields2cover::obj

