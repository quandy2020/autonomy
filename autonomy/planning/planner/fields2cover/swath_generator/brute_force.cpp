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
 * @brief Compare candidate swath orientations by objective cost.
 *
 * Ported from Fields2Cover (BSD-3, Wageningen University).
 */

#include <algorithm>
#include <cmath>
#include <iterator>
#include <numeric>
#include <stdexcept>
#include <utility>
#ifdef ALLOW_PARALLELIZATION
#include <execution>
#endif
#include <vector>
#include <limits>
#include "autonomy/common/math/math_utils.hpp"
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

double BruteForce::AdaptiveAngle(obj::SGObjective& objective, double width,
                                  const F2CCell& cell) {
  constexpr double kTurn = boost::math::constants::two_pi<double>();
  constexpr int kSamples = 24;
  constexpr size_t kMaxEdges = 8;
  std::vector<double> tested;
  tested.reserve(80);
  double best = 0.0;
  double best_cost = std::numeric_limits<double>::infinity();
  const auto evaluate = [&](double angle) {
    angle = ::autonomy::common::math::WrapAngle(angle);
    for (const double previous : tested) {
      const double delta = std::abs(previous - angle);
      if (std::min(delta, kTurn - delta) < 1e-9) return;
    }
    tested.push_back(angle);
    const double cost = ComputeCostOfAngle(objective, angle, width, cell);
    if (cost < best_cost) {
      best_cost = cost;
      best = angle;
    }
  };
  for (int i = 0; i < kSamples; ++i) evaluate(i * kTurn / kSamples);

  // Keep only the longest edges, including holes. Opposite headings can
  // produce different row offsets when the span is not a spacing multiple.
  std::vector<std::pair<double, double>> edges;
  edges.reserve(kMaxEdges + 1);
  for (const auto& ring : cell) {
    for (size_t i = 1; i < ring.size(); ++i) {
      const double length = ring[i].Distance(ring[i - 1]);
      if (length <= 1e-8 || (edges.size() == kMaxEdges && length <= edges.back().first)) {
        continue;
      }
      const double angle = (ring[i] - ring[i - 1]).GetAngleFromPoint();
      const auto at = std::find_if(edges.begin(), edges.end(),
                                   [length](const auto& edge) { return edge.first < length; });
      edges.emplace(at, length, angle);
      if (edges.size() > kMaxEdges) edges.pop_back();
    }
  }
  for (const auto& edge : edges) {
    for (int i = 0; i < 4; ++i) evaluate(edge.second + i * kTurn / 4.0);
  }
  double step = kTurn / kSamples;
  while (step > step_angle_) {
    step = std::max(step_angle_, step * 0.5);
    const double center = best;
    evaluate(center - step);
    evaluate(center + step);
  }
  return best;
}

double BruteForce::ComputeBestAngle(obj::SGObjective& objective,
                                    double op_width, const F2CCell& poly) {
  if (adaptive_) return AdaptiveAngle(objective, op_width, poly);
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

