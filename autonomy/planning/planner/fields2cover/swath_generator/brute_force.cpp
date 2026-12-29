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
 * @file brute_force.cpp
 * @brief Fields2Cover brute force implementation.
 *
 * Ported from Fields2Cover (BSD-3, Wageningen University).
 */



#include <algorithm>
#include <cmath>
#include <iterator>
#include <numeric>
#include <stdexcept>
#ifdef ALLOW_PARALLELIZATION
#include <execution>
#endif
#include <vector>
#include <limits>
#include "autonomy/planning/planner/fields2cover/swath_generator/brute_force.hpp"

namespace autonomy::planning::planner::fields2cover::sg {

double BruteForce::GetStepAngle() const {
  return step_angle_;
}

void BruteForce::SetStepAngle(double step_angle) {
  constexpr double kFullTurn = boost::math::constants::two_pi<double>();
  if (!std::isfinite(step_angle) || step_angle <= 0.0 ||
      step_angle > kFullTurn ||
      kFullTurn / step_angle > std::numeric_limits<int>::max()) {
    throw std::invalid_argument("Invalid swath search angle step");
  }
  step_angle_ = step_angle;
}

double BruteForce::ComputeBestAngle(obj::SGObjective& objective,
                                    double op_width, const F2CCell& poly) {
  const int count = static_cast<int>(
      boost::math::constants::two_pi<double>() / step_angle_);
  const auto cost_at = [&](int index) {
    return ComputeCostOfAngle(objective, index * step_angle_, op_width, poly);
  };
#ifdef ALLOW_PARALLELIZATION
  std::vector<double> costs(count);
  std::vector<int> indices(count);
  std::iota(indices.begin(), indices.end(), 0);
  std::transform(std::execution::par_unseq, indices.begin(), indices.end(),
                 costs.begin(), cost_at);
  const auto best = std::min_element(costs.begin(), costs.end());
  return std::distance(costs.begin(), best) * step_angle_;
#else
  // Preserve the first minimum without allocating two arrays per cell.
  int best_index = 0;
  double best_cost = cost_at(0);
  for (int i = 1; i < count; ++i) {
    const double cost = cost_at(i);
    if (cost < best_cost) {
      best_cost = cost;
      best_index = i;
    }
  }
  return best_index * step_angle_;
#endif
}

}  // namespace autonomy::planning::planner::fields2cover::sg

