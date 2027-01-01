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
 * @file graph2d.cpp
 * @brief Connect planar points for route searches.
 *
 * Ported from Fields2Cover (BSD-3, Wageningen University).
 */

#include <numeric>
#include "autonomy/planning/planner/fields2cover/types/graph2d.hpp"

namespace autonomy::planning::planner::fields2cover::types {

size_t Graph2D::EnsureNode(const Point& point) {
  const auto [node, inserted] =
      nodes_to_index_.try_emplace(point, nodes_to_index_.size());
  if (inserted) index_to_nodes_.emplace(node->second, point);
  return node->second;
}

std::optional<std::pair<size_t, size_t>> Graph2D::FindEndpoints(
    const Point& from, const Point& to) const {
  const auto source = nodes_to_index_.find(from);
  if (source == nodes_to_index_.end()) return std::nullopt;
  const auto target = nodes_to_index_.find(to);
  if (target == nodes_to_index_.end()) return std::nullopt;
  return std::make_pair(source->second, target->second);
}

Graph2D& Graph2D::AddDirectedEdge(
    const Point& from, const Point& to, int64_t cost) {
  const size_t source = EnsureNode(from);
  Graph::AddDirectedEdge(source, EnsureNode(to), cost);
  return *this;
}

Graph2D& Graph2D::AddEdge(const Point& i, const Point& j, int64_t cost) {
  const size_t source = EnsureNode(i);
  Graph::AddEdge(source, EnsureNode(j), cost);
  return *this;
}

Graph2D& Graph2D::AddDirectedEdge(const Point& from, const Point& to) {
  return AddDirectedEdge(from, to, int64_t(scale_ * from.Distance(to)));
}

Graph2D& Graph2D::AddEdge(const Point& i, const Point& j) {
  return AddEdge(i, j, int64_t(scale_ * i.Distance(j)));
}

Graph2D& Graph2D::AddDirectedEdge(
    const Point& from, const Point& to, Graph2D& short_path_g) {
  return AddDirectedEdge(from, to, short_path_g.ShortestPathCost(from, to));
}

Graph2D& Graph2D::AddEdge(
    const Point& i, const Point& j, Graph2D& short_path_g) {
  AddDirectedEdge(i, j, short_path_g.ShortestPathCost(i, j));
  return AddDirectedEdge(j, i, short_path_g.ShortestPathCost(j, i));
}


Graph2D& Graph2D::RemoveDirectedEdge(const Point& from, const Point& to) {
  if (const auto nodes = FindEndpoints(from, to)) {
    Graph::RemoveDirectedEdge(nodes->first, nodes->second);
  }
  return *this;
}

Graph2D& Graph2D::RemoveEdge(const Point& i, const Point& j) {
  if (const auto nodes = FindEndpoints(i, j)) {
    Graph::RemoveEdge(nodes->first, nodes->second);
  }
  return *this;
}

size_t Graph2D::NumNodes() const {
  return this->nodes_to_index_.size();
}

std::vector<Point> Graph2D::GetNodes() const {
  std::vector<Point> nodes;
  nodes.reserve(NumNodes());
  for (auto&& n : nodes_to_index_) {
    nodes.emplace_back(n.first);
  }
  return nodes;
}

bool Graph2D::HasNode(const Point& p) const {
  return this->nodes_to_index_.count(p) > 0;
}

size_t Graph2D::NodeToIndex(const Point& p) const {
  return this->nodes_to_index_.at(p);
}

Point Graph2D::IndexToNode(size_t id) const {
  return this->index_to_nodes_.at(id);
}

std::vector<Point> Graph2D::PathPoints(const std::vector<size_t>& indices) const {
  std::vector<Point> points;
  points.reserve(indices.size());
  for (const auto index : indices) points.push_back(IndexToNode(index));
  return points;
}

std::vector<std::vector<Point>> Graph2D::AllPathsBetween(
    const Point& from, const Point& to) const {
  const auto nodes = FindEndpoints(from, to);
  if (!nodes) return {};
  const auto paths = Graph::AllPathsBetween(nodes->first, nodes->second);
  std::vector<std::vector<Point>> routes;
  routes.reserve(paths.size());
  for (const auto& path : paths) routes.push_back(PathPoints(path));
  return routes;
}

std::vector<Point> Graph2D::ShortestPath(
    const Point& from, const Point& to, int64_t INF) {
  const auto nodes = FindEndpoints(from, to);
  if (!nodes) return {};
  return PathPoints(Graph::ShortestPath(nodes->first, nodes->second, INF));
}

int64_t Graph2D::ShortestPathCost(
    const Point& from, const Point& to, int64_t INF) {
  const auto nodes = FindEndpoints(from, to);
  return nodes ? Graph::ShortestPathCost(nodes->first, nodes->second, INF) : INF;
}

}  // namespace autonomy::planning::planner::fields2cover::types


