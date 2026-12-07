/*
 * Copyright (c) 2021, Chao Cao.
 * Native adaptation Copyright 2026 The Openbot Authors.
 *
 * Based on TARE graph, distributed under BSD terms.
 */

/**
 * @file graph.cpp
 * @brief Search an in-memory directed graph for the minimum-cost route.
 */
#include "autonomy/planning/planner/tare_planner/routing/graph.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>
#include <stdexcept>
#include <tuple>

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

std::size_t Graph::AddNode(const Eigen::Vector3d& position) {
    if (!position.allFinite()) throw std::invalid_argument("invalid TARE graph position");
    nodes_.push_back({position, {}});
    return nodes_.size() - 1;
}

bool Graph::SetNodePosition(std::size_t node, const Eigen::Vector3d& position) {
    if (node > nodes_.size() || !position.allFinite()) return false;
    if (node == nodes_.size()) {
        AddNode(position);
    } else {
        nodes_[node].position = position;
        /*
         * Previously admitted lengths may no longer bound the new geometry.
         */
        euclidean_heuristic_ = false;
    }
    return true;
}

bool Graph::AddOneWayEdge(std::size_t from, std::size_t to, double distance) {
    if (from >= nodes_.size() || to >= nodes_.size() ||
        !std::isfinite(distance) || distance < 0) {
        return false;
    }
    nodes_[from].edges.push_back({to, distance});
    const double lower_bound = (nodes_[to].position - nodes_[from].position).stableNorm();
    if (!std::isfinite(lower_bound) || distance < lower_bound) {
        euclidean_heuristic_ = false;
    }
    return true;
}

bool Graph::AddTwoWayEdge(std::size_t from, std::size_t to, double distance) {
    const bool previous_heuristic = euclidean_heuristic_;
    if (!AddOneWayEdge(from, to, distance)) return false;
    try {
        return AddOneWayEdge(to, from, distance);
    } catch (...) {
        nodes_[from].edges.pop_back();
        euclidean_heuristic_ = previous_heuristic;
        throw;
    }
}

std::optional<double> Graph::ShortestPath(std::size_t from, std::size_t to,
                                           std::vector<std::size_t>* path) const {
    if (path) path->clear();
    if (from >= nodes_.size() || to >= nodes_.size()) return std::nullopt;
    using Entry = std::tuple<double, double, std::size_t>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
    std::vector<double> cost(nodes_.size(), std::numeric_limits<double>::infinity());
    std::vector<std::size_t> predecessor(path ? nodes_.size() : 0, nodes_.size());
    const auto heuristic = [&](std::size_t node) {
        if (!euclidean_heuristic_) return 0.0;
        const double distance = (nodes_[to].position - nodes_[node].position).stableNorm();
        return std::isfinite(distance) ? distance : 0.0;
    };

    cost[from] = 0;
    queue.emplace(heuristic(from), 0, from);
    while (!queue.empty()) {
        const auto entry = queue.top();
        queue.pop();
        const auto distance = std::get<1>(entry);
        const auto node = std::get<2>(entry);
        if (distance != cost[node]) continue;
        if (node == to) {
            if (path) {
                for (auto cursor = to; cursor != from; cursor = predecessor[cursor]) {
                    path->push_back(cursor);
                }
                path->push_back(from);
                std::reverse(path->begin(), path->end());
            }
            return distance;
        }
        for (const auto& edge : nodes_[node].edges) {
            const double candidate = distance + edge.distance;
            if (candidate >= cost[edge.to]) continue;
            cost[edge.to] = candidate;
            if (path) predecessor[edge.to] = node;
            queue.emplace(candidate + heuristic(edge.to), candidate, edge.to);
        }
    }
    return std::nullopt;
}

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
