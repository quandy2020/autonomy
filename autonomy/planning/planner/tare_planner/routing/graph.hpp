/*
 * Copyright (c) 2021, Chao Cao.
 * Native adaptation Copyright 2026 The Openbot Authors.
 *
 * Based on TARE graph, distributed under BSD terms.
 */

/**
 * @file graph.hpp
 * @brief Directed graph and weighted shortest-path queries.
 */
#pragma once

#include <cstddef>
#include <optional>
#include <vector>

#include <Eigen/Core>

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Weighted directed graph for local TARE viewpoints or connections.
 * @details Callers supply validated edges. Global route feasibility is owned by FAR.
 */
class Graph {
public:
    /**
     * @brief Append a vertex with a stable zero-based index.
     * @param[in] position Vertex position in the graph frame, in metres.
     * @return Index assigned to the vertex.
     * @throws std::invalid_argument If a coordinate is nonfinite.
     */
    std::size_t AddNode(const Eigen::Vector3d& position);

    /**
     * @brief Update a vertex position or append at the next unused index.
     * @param[in] node Existing index, or the current node count to append.
     * @param[in] position New position in the graph frame.
     * @return True on success. Sparse indices and nonfinite positions are rejected.
     */
    bool SetNodePosition(std::size_t node, const Eigen::Vector3d& position);

    /**
     * @brief Add a directed edge after validating its indices and cost.
     * @param[in] from Source index.
     * @param[in] to Destination index.
     * @param[in] distance Finite, nonnegative edge distance, in metres.
     * @return True if the edge was added.
     */
    bool AddOneWayEdge(std::size_t from, std::size_t to, double distance);

    /**
     * @brief Add reciprocal edges with the same cost.
     * @param[in] from First endpoint index.
     * @param[in] to Second endpoint index.
     * @param[in] distance Finite, nonnegative distance in both directions, in metres.
     * @return True if both connections were added.
     */
    bool AddTwoWayEdge(std::size_t from, std::size_t to, double distance);

    /**
     * @brief Find a minimum-cost route over the supplied graph edges.
     * @param[in] from Source index.
     * @param[in] to Destination index.
     * @param[out] path Optional ordered vertex indices, cleared before search.
     * @return Distance in metres, or std::nullopt if unreachable or out of range.
     * @details Uses Euclidean A* when every edge satisfies the distance lower
     *          bound. Falls back to Dijkstra for other valid edge weights.
     */
    std::optional<double> ShortestPath(std::size_t from, std::size_t to,
                                       std::vector<std::size_t>* path = nullptr) const;

private:
    struct Edge {
        // Destination in the graph's node array.
        std::size_t to;

        // Forward edge distance in metres.
        double distance;
    };

    struct Node {
        // Three-dimensional vertex position in the graph frame.
        Eigen::Vector3d position;

        // Outgoing connections with their costs stored together.
        std::vector<Edge> edges;
    };

    // Stable indexed vertices and their directed adjacency lists.
    std::vector<Node> nodes_;

    // False if any edge violates the Euclidean A* lower bound.
    bool euclidean_heuristic_ = true;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
