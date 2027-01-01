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
 * @file route_optimization.cpp
 * @brief Optimize swath traversal order and direction under a time budget.
 *
 * Ported from Fields2Cover (BSD-3, Wageningen University).
 */

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstddef>
#include <utility>
#include <vector>
#include "autonomy/planning/planner/fields2cover/route_planning/route_planner_base.hpp"

namespace autonomy::planning::planner::fields2cover::rp {

namespace {

constexpr int64_t kUnreachableCost = 1000000000000000LL;  // Matches Graph INF.

int64_t SaturatingAdd(int64_t a, int64_t b) {
  if (a >= kUnreachableCost || b >= kUnreachableCost) {
    return kUnreachableCost;
  }
  if (b > kUnreachableCost - a) {
    return kUnreachableCost;
  }
  return a + b;
}

struct SwathUnit {
  int start{-1};
  int mid{-1};
  int end{-1};
  bool reversible{false};
  bool reversed{false};

  int Entry() const { return reversed ? end : start; }
  int Exit() const { return reversed ? start : end; }
};

bool ExtractSwathUnits(const F2CGraph2D& cov_graph, int n, int depot,
                       std::vector<SwathUnit>* units) {
  units->clear();
  if (n <= 1 || (n - 1) % 3 != 0) {
    return false;
  }
  std::vector<std::vector<std::pair<int, int64_t>>> out_edges(n);
  std::vector<std::vector<std::pair<int, int64_t>>> in_edges(n);
  for (int u = 0; u < n; ++u) {
    for (size_t v_sz : cov_graph.GetEdgesFrom(static_cast<size_t>(u))) {
      const int v = static_cast<int>(v_sz);
      if (v < 0 || v >= n) {
        continue;
      }
      const int64_t c = cov_graph.GetCostFromEdge(
          static_cast<size_t>(u), v_sz, kUnreachableCost);
      out_edges[u].emplace_back(v, c);
      in_edges[v].emplace_back(u, c);
    }
  }

  std::vector<uint8_t> used(static_cast<size_t>(n), 0);
  used[static_cast<size_t>(depot)] = 1;
  for (int m = 0; m < n; ++m) {
    if (m == depot) {
      continue;
    }
    if (out_edges[m].size() == 2 && in_edges[m].size() == 2) {
      const int a = out_edges[m][0].first;
      const int b = out_edges[m][1].first;
      const bool zero_out =
          out_edges[m][0].second == 0 && out_edges[m][1].second == 0;
      const bool matching_in =
          ((in_edges[m][0].first == a && in_edges[m][1].first == b) ||
           (in_edges[m][0].first == b && in_edges[m][1].first == a)) &&
          in_edges[m][0].second == 0 && in_edges[m][1].second == 0;
      if (zero_out && matching_in && a != b && !used[m] && !used[a] && !used[b]) {
        used[m] = used[a] = used[b] = 1;
        units->push_back({a, m, b, true, false});
      }
    } else if (in_edges[m].size() == 1 && out_edges[m].size() == 1) {
      const int a = in_edges[m][0].first;
      const int b = out_edges[m][0].first;
      const bool zero_edges =
          in_edges[m][0].second == 0 && out_edges[m][0].second == 0;
      if (zero_edges && a != b && !used[m] && !used[a] && !used[b]) {
        used[m] = used[a] = used[b] = 1;
        units->push_back({a, m, b, false, false});
      }
    }
  }
  return 3 * units->size() == static_cast<size_t>(n - 1);
}

}  // namespace

std::vector<long long int> RoutePlannerBase::ComputeBestRoute(
    const F2CGraph2D& cov_graph, bool show_log, long int time_limit_seconds,
    bool use_guided_local_search) const {
  (void)show_log;
  (void)use_guided_local_search;
  const int n = static_cast<int>(cov_graph.NumNodes());
  if (n <= 1) {
    return {};
  }
  const int depot = n - 1;
  auto cost = [&cov_graph](int from, int to) -> int64_t {
    return cov_graph.GetCostFromEdge(static_cast<size_t>(from),
                                     static_cast<size_t>(to),
                                     kUnreachableCost);
  };

  const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::seconds(std::max<long int>(time_limit_seconds, 0));

  // Preferred path: solve TSP over atomic (start, mid, end) swath triples so
  // 2-opt never splits a swath in half.
  std::vector<SwathUnit> units;
  if (ExtractSwathUnits(cov_graph, n, depot, &units) && !units.empty()) {
    const size_t num_units = units.size();
    std::vector<size_t> order;
    order.reserve(num_units);
    std::vector<uint8_t> visited(num_units, 0);

    int current = depot;
    for (size_t step = 0; step < num_units; ++step) {
      size_t best_u = 0;
      bool best_found = false;
      bool best_rev = false;
      int64_t best_cost = kUnreachableCost;
      for (size_t u = 0; u < num_units; ++u) {
        if (visited[u]) {
          continue;
        }
        const int64_t c_fwd = cost(current, units[u].start);
        if (!best_found || c_fwd < best_cost) {
          best_found = true;
          best_u = u;
          best_rev = false;
          best_cost = c_fwd;
        }
        if (units[u].reversible) {
          const int64_t c_rev = cost(current, units[u].end);
          if (c_rev < best_cost) {
            best_u = u;
            best_rev = true;
            best_cost = c_rev;
          }
        }
      }
      if (!best_found) {
        break;
      }
      visited[best_u] = 1;
      units[best_u].reversed = best_rev;
      order.push_back(best_u);
      current = units[best_u].Exit();
    }

    auto order_cost = [&]() -> int64_t {
      if (order.empty()) {
        return 0;
      }
      int64_t total = cost(depot, units[order.front()].Entry());
      for (size_t i = 0; i + 1 < order.size(); ++i) {
        total = SaturatingAdd(
            total, cost(units[order[i]].Exit(), units[order[i + 1]].Entry()));
      }
      total = SaturatingAdd(total, cost(units[order.back()].Exit(), depot));
      return total;
    };

    bool symmetric = true;
    for (size_t a = 0; a < num_units && symmetric; ++a) {
      if (!units[a].reversible) {
        symmetric = false;
        break;
      }
    }
    if (symmetric) {
      for (size_t a = 0; a < num_units && symmetric; ++a) {
        for (size_t b = a + 1; b < num_units && symmetric; ++b) {
          for (int ea : {units[a].start, units[a].end}) {
            for (int eb : {units[b].start, units[b].end}) {
              if (cost(ea, eb) != cost(eb, ea)) {
                symmetric = false;
                break;
              }
            }
          }
        }
        if (cost(depot, units[a].start) != cost(units[a].start, depot) ||
            cost(depot, units[a].end) != cost(units[a].end, depot)) {
          symmetric = false;
        }
      }
    }

    bool improved = true;
    while (improved && std::chrono::steady_clock::now() < deadline) {
      improved = false;
      // 1-swath orientation flip improvement for reversible swaths.
      for (size_t i = 0; i < order.size(); ++i) {
        SwathUnit& u = units[order[i]];
        if (!u.reversible) {
          continue;
        }
        const int prev_node = (i == 0) ? depot : units[order[i - 1]].Exit();
        const int next_node =
            (i + 1 == order.size()) ? depot : units[order[i + 1]].Entry();
        const int64_t cur_c =
            SaturatingAdd(cost(prev_node, u.Entry()), cost(u.Exit(), next_node));
        const int64_t alt_c =
            SaturatingAdd(cost(prev_node, u.Exit()), cost(u.Entry(), next_node));
        if (alt_c < cur_c) {
          u.reversed = !u.reversed;
          improved = true;
        }
      }

      // 2-opt segment reversal on atomic swath units (O(1) delta when symmetric).
      for (size_t i = 0; i + 1 < order.size(); ++i) {
        for (size_t k = i + 1; k < order.size(); ++k) {
          if (symmetric) {
            const int prev_node = (i == 0) ? depot : units[order[i - 1]].Exit();
            const int next_node =
                (k + 1 == order.size()) ? depot : units[order[k + 1]].Entry();
            const int64_t old_c = SaturatingAdd(
                cost(prev_node, units[order[i]].Entry()),
                cost(units[order[k]].Exit(), next_node));
            const int64_t new_c = SaturatingAdd(
                cost(prev_node, units[order[k]].Exit()),
                cost(units[order[i]].Entry(), next_node));
            if (new_c < old_c) {
              std::reverse(order.begin() + static_cast<std::ptrdiff_t>(i),
                           order.begin() + static_cast<std::ptrdiff_t>(k + 1));
              for (size_t idx = i; idx <= k; ++idx) {
                units[order[idx]].reversed = !units[order[idx]].reversed;
              }
              improved = true;
            }
          } else {
            const int64_t old_total = order_cost();
            std::reverse(order.begin() + static_cast<std::ptrdiff_t>(i),
                         order.begin() + static_cast<std::ptrdiff_t>(k + 1));
            if (order_cost() < old_total) {
              improved = true;
            } else {
              std::reverse(order.begin() + static_cast<std::ptrdiff_t>(i),
                           order.begin() + static_cast<std::ptrdiff_t>(k + 1));
            }
          }
        }
      }
    }

    std::vector<long long int> v_id;
    v_id.reserve(order.size() * 3);
    for (size_t idx : order) {
      const SwathUnit& u = units[idx];
      v_id.push_back(u.Entry());
      v_id.push_back(u.mid);
      v_id.push_back(u.Exit());
    }
    return v_id;
  }

  // Fallback for custom coverage graphs that do not partition cleanly into
  // (start, mid, end) triples.
  std::vector<int> tour;
  tour.reserve(static_cast<size_t>(n - 1));
  std::vector<uint8_t> visited(static_cast<size_t>(n), 0);
  visited[static_cast<size_t>(depot)] = 1;
  int current = depot;
  for (int step = 0; step < n - 1; ++step) {
    int best = -1;
    int64_t best_cost = kUnreachableCost;
    for (int cand = 0; cand < n; ++cand) {
      if (visited[static_cast<size_t>(cand)]) {
        continue;
      }
      const int64_t c = cost(current, cand);
      if (best < 0 || c < best_cost) {
        best = cand;
        best_cost = c;
      }
    }
    if (best < 0) {
      break;
    }
    visited[static_cast<size_t>(best)] = 1;
    tour.push_back(best);
    current = best;
  }

  auto tour_cost = [&](const std::vector<int>& t) -> int64_t {
    if (t.empty()) {
      return 0;
    }
    int64_t total = cost(depot, t.front());
    for (size_t i = 0; i + 1 < t.size(); ++i) {
      total = SaturatingAdd(total, cost(t[i], t[i + 1]));
    }
    total = SaturatingAdd(total, cost(t.back(), depot));
    return total;
  };

  int64_t best_total = tour_cost(tour);
  bool improved = true;
  while (improved && std::chrono::steady_clock::now() < deadline) {
    improved = false;
    for (size_t i = 0; i + 1 < tour.size(); ++i) {
      for (size_t k = i + 1; k < tour.size(); ++k) {
        std::reverse(tour.begin() + static_cast<std::ptrdiff_t>(i),
                     tour.begin() + static_cast<std::ptrdiff_t>(k + 1));
        const int64_t cand_total = tour_cost(tour);
        if (cand_total < best_total) {
          best_total = cand_total;
          improved = true;
        } else {
          std::reverse(tour.begin() + static_cast<std::ptrdiff_t>(i),
                       tour.begin() + static_cast<std::ptrdiff_t>(k + 1));
        }
      }
    }
  }

  std::vector<long long int> v_id;
  v_id.reserve(tour.size());
  for (int id : tour) {
    v_id.push_back(id);
  }
  return v_id;
}

}  // namespace autonomy::planning::planner::fields2cover::rp


