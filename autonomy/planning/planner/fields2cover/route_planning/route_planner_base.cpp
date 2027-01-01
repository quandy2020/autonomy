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
 * @file route_planner_base.cpp
 * @brief Order coverage work and connect swath groups.
 *
 * Ported from Fields2Cover (BSD-3, Wageningen University).
 */

#include <algorithm>
#include <utility>
#include <vector>
#include "autonomy/planning/planner/fields2cover/route_planning/route_planner_base.hpp"

namespace autonomy::planning::planner::fields2cover::rp {

F2CRoute RoutePlannerBase::GenRoute(
    const F2CCells& cells, const F2CSwathsByCells& swaths,
    bool show_log, double d_tol, bool redirect_swaths,
    long int time_limit_seconds, bool search_for_optimum) {
  F2CGraph2D shortest_graph = CreateShortestGraph(cells, swaths, d_tol);

  F2CGraph2D cov_graph = CreateCoverageGraph(
      cells, swaths, shortest_graph, d_tol, redirect_swaths);

  std::vector<long long int> v_route = ComputeBestRoute(
      cov_graph, show_log, time_limit_seconds, search_for_optimum);
  return TransformSolutionToRoute(
      v_route, swaths, cov_graph, shortest_graph);
}

void RoutePlannerBase::SetStartAndEndPoint(const F2CPoint& p) {
  this->r_start_end = p;
}

F2CGraph2D RoutePlannerBase::CreateShortestGraph(
    const F2CCells& cells, const F2CSwathsByCells& swaths_by_cells,
    double d_tol) const {
  F2CGraph2D g;
  // Connect each swath end to the border of the cell it belongs to. An end
  // outside every cell is left out: a line to the nearest border would cross
  // whatever lies between.
  auto AddBorderEdge = [&g, &cells, d_tol] (const F2CPoint& p) {
    F2CCell cell = cells.GetCellWherePoint(p, d_tol);
    if (!cell.IsEmpty()) {
      g.AddEdge(p, cell.ClosestPointOnBorderTo(p));
    }
  };
  for (auto&& swaths : swaths_by_cells) {
    for (auto&& s : swaths) {
      AddBorderEdge(s.StartPoint());
      AddBorderEdge(s.EndPoint());
    }
  }

  // Add points in the border
  for (auto&& cell : cells) {
    for (auto&& ring : cell) {
      for (size_t i = 0; i < ring.size()-1; ++i) {
        g.AddEdge(ring.GetGeometry(i), ring.GetGeometry(i+1));
      }
    }
  }

  // Add start and end point if they exists. Unlike a swath end, this point
  // is allowed to sit outside the field, so it always gets its border edge.
  if (this->r_start_end) {
    g.AddEdge(*r_start_end, cells.ClosestPointOnBorderTo(*r_start_end));
  }

  std::vector<F2CPoint> nodes = g.GetNodes();

  // Connect nodes that are near other edges.
  for (int i = 0; i < 2; ++i) {
    auto edges = g.GetEdges();
    for (auto&& edge : edges) {
      size_t from = edge.first;
      for (auto&& e : edge.second) {
        size_t to = e.first;

        F2CLineString border {g.IndexToNode(from), g.IndexToNode(to)};
        for (auto&& n : nodes) {
          if (n != border[0] && n != border[1] && n.Distance(border) < d_tol) {
            g.AddEdge(border[0], n);
            g.AddEdge(n, border[1]);
            g.RemoveEdge(border[0], border[1]);
          }
        }
      }
    }
  }
  return g;
}


F2CGraph2D RoutePlannerBase::CreateCoverageGraph(
    const F2CCells& cells, const F2CSwathsByCells& swaths_by_cells,
    F2CGraph2D& shortest_graph,
    double d_tol, bool redirect_swaths) const {
  F2CGraph2D g;
  for (auto&& swaths : swaths_by_cells) {
    for (auto&& s : swaths) {
      F2CPoint mid_p {(s.StartPoint() + s.EndPoint()) * 0.5};
      if (redirect_swaths) {
        g.AddEdge(s.StartPoint(), mid_p, 0);
        g.AddEdge(s.EndPoint(), mid_p, 0);
      } else {
        g.AddDirectedEdge(s.StartPoint(), mid_p, 0);
        g.AddDirectedEdge(mid_p, s.EndPoint(), 0);
      }
    }
  }

  for (const auto& swaths1 : swaths_by_cells) {
    for (const auto& s1 : swaths1) {
      auto s1_s = s1.StartPoint();
      auto s1_e = s1.EndPoint();
      for (const auto& swaths2 : swaths_by_cells) {
        for (const auto& s2 : swaths2) {
          auto s2_s = s2.StartPoint();
          auto s2_e = s2.EndPoint();
          if (redirect_swaths) {
            g.AddEdge(s1_s, s2_s, shortest_graph);
            g.AddEdge(s1_e, s2_e, shortest_graph);
            g.AddEdge(s1_s, s2_e, shortest_graph);
            g.AddEdge(s1_e, s2_s, shortest_graph);
          } else {
            g.AddDirectedEdge(s1_e, s2_s, shortest_graph);
          }
        }
      }
    }
  }

  F2CPoint deposit(-1e8, -1e8);  // Arbitrary point
  if (this->r_start_end) {
    deposit = *this->r_start_end;
  }

  for (auto&& swaths : swaths_by_cells) {
    for (auto&& s : swaths) {
      if (this->r_start_end) {
        g.AddEdge(s.StartPoint(), deposit, shortest_graph);
        g.AddEdge(s.EndPoint(), deposit, shortest_graph);
      } else {
        g.AddEdge(s.StartPoint(), deposit, 0);
        g.AddEdge(s.EndPoint(), deposit, 0);
      }
    }
  }
  return g;
}

F2CRoute RoutePlannerBase::TransformSolutionToRoute(
    const std::vector<long long int>& route_ids,
    const F2CSwathsByCells& swaths_by_cells,
    const F2CGraph2D& coverage_graph,
    F2CGraph2D& shortest_graph) const {
  F2CRoute route;
  if (route_ids.size() < 3) {
    return route;
  }
  // Cache endpoints once in the original order. Only the selected swath
  // needs an independent path because reversing it must not alter the input.
  struct Candidate {
    const F2CSwath* swath;
    F2CPoint start;
    F2CPoint end;
  };
  std::vector<Candidate> candidates;
  candidates.reserve(swaths_by_cells.SizeTotal());
  for (const auto& group : swaths_by_cells) {
    for (const auto& swath : group) {
      candidates.push_back({&swath, swath.StartPoint(), swath.EndPoint()});
    }
  }
  for (size_t i = 0; i + 2 < route_ids.size(); ++i) {
    const auto start = coverage_graph.IndexToNode(route_ids[i]);
    const auto end = coverage_graph.IndexToNode(route_ids[i + 2]);
    for (const auto& candidate : candidates) {
      const bool forward = start == candidate.start && end == candidate.end;
      if (!forward && !(end == candidate.start && start == candidate.end)) continue;
      auto swath = candidate.swath->Clone();
      if (!forward) swath.Reverse();
      if (route.IsEmpty() && r_start_end) {
        route.AddConnection(shortest_graph.ShortestPath(
            *r_start_end, swath.StartPoint()));
      }
      route.AddSwath(swath, shortest_graph);
      break;
    }
  }
  if (r_start_end && !route.IsEmpty()) {
    route.AddConnection(shortest_graph.ShortestPath(
          route.EndPoint(), *r_start_end));
  }
  return route;
}

}  // namespace autonomy::planning::planner::fields2cover::rp


