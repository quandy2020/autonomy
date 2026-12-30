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
 * @file region_orderer.cpp
 * @brief TSP ordering implementation.
 */

#include "autonomy/task/navigation/coverage/region_orderer.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace autonomy::task::coverage {
namespace {

constexpr double kInfinity = std::numeric_limits<double>::infinity();
constexpr std::size_t kExactLimit = 12;

/// Match the finite unreachable sentinel used by MapConnector::Distances.
double TravelCost(double value) {
  return value >= 0.0 && value < std::numeric_limits<double>::max() / 4.0
             ? value : kInfinity;
}

/**
 * @brief Minimize directed open-tour cost, without a return leg.
 * @param count Number of rooms.
 * @param cost Edge lookup. Index count denotes the robot start.
 * @return A complete permutation or an empty result if no route was found.
 */
template <typename Cost>
RegionOrderer::Result OrderRooms(std::size_t count, const Cost& cost) {
  RegionOrderer::Result result;
  if (count == 0) return result;
  result.order.reserve(count);
  if (count <= kExactLimit) {
    // tail[mask, i] starts at i and visits exactly mask. Increasing masks
    // guarantee that every smaller subproblem has already been solved.
    const std::size_t states = std::size_t{1} << count;
    std::vector<double> tail(states * count, 0.0);
    const auto next_room = [&](std::size_t from, std::size_t mask) {
      double best = kInfinity;
      std::size_t selected = count;
      for (std::size_t to = 0; to < count; ++to) {
        const std::size_t bit = std::size_t{1} << to;
        if (!(mask & bit)) continue;
        const double candidate = cost(from, to) + tail[(mask ^ bit) * count + to];
        if (candidate < best) {
          best = candidate;
          selected = to;
        }
      }
      return std::make_pair(best, selected);
    };
    for (std::size_t mask = 1; mask < states; ++mask) {
      for (std::size_t i = 0; i < count; ++i) {
        if (!(mask & (std::size_t{1} << i))) {
          tail[mask * count + i] = next_room(i, mask).first;
        }
      }
    }
    std::size_t current = count;
    for (std::size_t mask = states - 1; mask != 0;) {
      const auto [distance, next] = next_room(current, mask);
      if (next == count) return {};
      if (current == count) result.distance = distance;
      result.order.push_back(next);
      mask ^= std::size_t{1} << next;
      current = next;
    }
    return result;
  }

  auto& order = result.order;
  std::vector<bool> visited(count, false);
  std::size_t current = count;
  while (order.size() < count) {
    double best = kInfinity;
    std::size_t next = count;
    for (std::size_t i = 0; i < count; ++i) {
      if (visited[i]) continue;
      const double distance = cost(current, i);
      if (distance < best) {
        best = distance;
        next = i;
      }
    }
    if (next == count) return {};
    visited[next] = true;
    order.push_back(next);
    current = next;
  }

  // Each pass scans O(n²) reversals. Include every reversed internal edge
  // in the delta because A -> B and B -> A can have different costs.
  constexpr int kMaxPasses = 32;
  for (int pass = 0; pass < kMaxPasses; ++pass) {
    double best_delta = -1e-9;
    std::size_t first = 0;
    std::size_t last = 0;
    for (std::size_t i = 0; i + 1 < count; ++i) {
      const auto before = i == 0 ? count : order[i - 1];
      const double incoming = cost(before, order[i]);
      double reversed = 0.0;
      for (std::size_t j = i + 1; j < count; ++j) {
        reversed += cost(order[j], order[j - 1]) - cost(order[j - 1], order[j]);
        if (!std::isfinite(reversed)) break;
        double delta = reversed + cost(before, order[j]) - incoming;
        if (j + 1 < count) {
          delta += cost(order[i], order[j + 1]) - cost(order[j], order[j + 1]);
        }
        if (delta < best_delta) {
          best_delta = delta;
          first = i;
          last = j;
        }
      }
    }
    if (first == last) break;
    std::reverse(order.begin() + first, order.begin() + last + 1);
  }
  result.distance = cost(count, order.front());
  for (std::size_t i = 1; i < count; ++i) {
    result.distance += cost(order[i - 1], order[i]);
  }
  return result;
}

}  // namespace

RegionOrderer::Result RegionOrderer::Order(
    const std::vector<std::pair<double, double>>& centroids, double start_x,
    double start_y) {
  const auto start = std::make_pair(start_x, start_y);
  return OrderRooms(centroids.size(), [&](std::size_t from, std::size_t to) {
    const auto& a = from == centroids.size() ? start : centroids[from];
    const auto& b = centroids[to];
    return TravelCost(std::hypot(a.first - b.first, a.second - b.second));
  });
}

RegionOrderer::Result RegionOrderer::Order(
    const std::vector<std::vector<double>>& costs,
    const std::vector<double>& from_start) {
  const auto count = costs.size();
  if (from_start.size() != count) return {};
  for (const auto& row : costs) {
    if (row.size() != count) return {};
  }
  return OrderRooms(count, [&](std::size_t from, std::size_t to) {
    return TravelCost(from == count ? from_start[to] : costs[from][to]);
  });
}

}  // namespace autonomy::task::coverage
