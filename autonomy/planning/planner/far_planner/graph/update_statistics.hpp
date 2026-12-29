/*
 * Copyright 2026 The Openbot Authors (duyongquan)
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
 * @file update_statistics.hpp
 * @brief Counters collected during one graph update.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_GRAPH_UPDATE_STATISTICS_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_GRAPH_UPDATE_STATISTICS_HPP_

#include <cstddef>

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::GraphUpdateStatistics
 * @brief Counters collected during one graph update.
 *
 * FarRoutePlanner fills these counters after Scheduler::UpdateGraph().
 * Getters, setters, and increment helpers keep the fields private.
 */
class GraphUpdateStatistics {
public:
    /**
     * @brief Construct counters with every field cleared.
     */
    GraphUpdateStatistics();

    /**
     * @brief Clear every counter for a new update.
     *
     * Restores the same zeroed state as the constructor.
     */
    void Reset();

    /**
     * @brief Newly extracted navigation vertices.
     *
     * FarRoutePlanner stores the increase in encoded graph node count.
     *
     * @return New-node count.
     */
    std::size_t NewNodes() const { return new_nodes_; }

    /**
     * @brief Set the newly extracted navigation-vertex count.
     *
     * @param[in] value Newly extracted navigation vertices.
     */
    void SetNewNodes(std::size_t value) { new_nodes_ = value; }

    /**
     * @brief Add one newly extracted navigation vertex.
     */
    void IncrementNewNodes() { ++new_nodes_; }

    /**
     * @brief Newly extracted internavigation waypoints.
     *
     * FarRoutePlanner counts live internavigation vertices after the update.
     *
     * @return New internavigation-waypoint count.
     */
    std::size_t NewNavigationPoints() const { return new_navigation_points_; }

    /**
     * @brief Set the newly extracted internavigation-waypoint count.
     *
     * @param[in] value Newly extracted internavigation waypoints.
     */
    void SetNewNavigationPoints(std::size_t value) { new_navigation_points_ = value; }

    /**
     * @brief Add one newly extracted internavigation waypoint.
     */
    void IncrementNewNavigationPoints() { ++new_navigation_points_; }

    /**
     * @brief Newly accepted visibility edges.
     *
     * FarRoutePlanner stores the increase in encoded graph edge count.
     *
     * @return New-edge count.
     */
    std::size_t NewEdges() const { return new_edges_; }

    /**
     * @brief Set the newly accepted visibility-edge count.
     *
     * @param[in] value Newly accepted visibility edges.
     */
    void SetNewEdges(std::size_t value) { new_edges_ = value; }

    /**
     * @brief Add one newly accepted visibility edge.
     */
    void IncrementNewEdges() { ++new_edges_; }

    /**
     * @brief True when the update rebuilt the graph instead of incrementing it.
     *
     * Set when the map epoch changed or the overlay changed.
     *
     * @return Full-refresh flag.
     */
    bool FullRefresh() const { return full_refresh_; }

    /**
     * @brief Set whether the update rebuilt the graph.
     *
     * @param[in] value True when the update rebuilt the graph.
     */
    void SetFullRefresh(bool value) { full_refresh_ = value; }

    /**
     * @brief Contour edges present after the update.
     *
     * Counted as unique undirected contour pairs among live non-odometry
     * vertices.
     *
     * @return Contour-edge count.
     */
    std::size_t ContourEdges() const { return contour_edges_; }

    /**
     * @brief Set the contour-edge count present after the update.
     *
     * @param[in] value Contour edges present after the update.
     */
    void SetContourEdges(std::size_t value) { contour_edges_ = value; }

    /**
     * @brief Add one contour edge.
     */
    void IncrementContourEdges() { ++contour_edges_; }

    /**
     * @brief Active vertices in the global graph.
     *
     * @return Active-vertex count.
     */
    std::size_t ActiveNodes() const { return active_nodes_; }

    /**
     * @brief Set the active-vertex count.
     *
     * @param[in] value Active vertices in the global graph.
     */
    void SetActiveNodes(std::size_t value) { active_nodes_ = value; }

    /**
     * @brief Add one active vertex.
     */
    void IncrementActiveNodes() { ++active_nodes_; }

    /**
     * @brief Vertices inside the near sensor range.
     *
     * @return Near-vertex count.
     */
    std::size_t NearNodes() const { return near_nodes_; }

    /**
     * @brief Set the near-vertex count.
     *
     * @param[in] value Vertices inside the near sensor range.
     */
    void SetNearNodes(std::size_t value) { near_nodes_ = value; }

    /**
     * @brief Add one near vertex.
     */
    void IncrementNearNodes() { ++near_nodes_; }

    /**
     * @brief Vertices inside the wider near range.
     *
     * @return Wide-range vertex count.
     */
    std::size_t WideNodes() const { return wide_nodes_; }

    /**
     * @brief Set the wide-range vertex count.
     *
     * @param[in] value Vertices inside the wider near range.
     */
    void SetWideNodes(std::size_t value) { wide_nodes_ = value; }

    /**
     * @brief Add one wide-range vertex.
     */
    void IncrementWideNodes() { ++wide_nodes_; }

    /**
     * @brief Vertices whose surrounding terrain has been observed.
     *
     * FarRoutePlanner also copies this count into PlannerMetrics.
     *
     * @return Covered-vertex count.
     */
    std::size_t CoveredNodes() const { return covered_nodes_; }

    /**
     * @brief Set the covered-vertex count.
     *
     * @param[in] value Vertices whose surrounding terrain has been observed.
     */
    void SetCoveredNodes(std::size_t value) { covered_nodes_ = value; }

    /**
     * @brief Add one covered vertex.
     */
    void IncrementCoveredNodes() { ++covered_nodes_; }

    /**
     * @brief Vertices whose position and direction filters have settled.
     *
     * @return Finalized-vertex count.
     */
    std::size_t FinalizedNodes() const { return finalized_nodes_; }

    /**
     * @brief Set the finalized-vertex count.
     *
     * @param[in] value Vertices whose position and direction filters have settled.
     */
    void SetFinalizedNodes(std::size_t value) { finalized_nodes_ = value; }

    /**
     * @brief Add one finalized vertex.
     */
    void IncrementFinalizedNodes() { ++finalized_nodes_; }

private:
    // Newly extracted navigation vertices.
    std::size_t new_nodes_ = 0;

    // Newly extracted internavigation waypoints.
    std::size_t new_navigation_points_ = 0;

    // Newly accepted visibility edges.
    std::size_t new_edges_ = 0;

    // True when the update rebuilt the graph instead of incrementing it.
    bool full_refresh_ = false;

    // Contour edges present after the update.
    std::size_t contour_edges_ = 0;

    // Active vertices in the global graph.
    std::size_t active_nodes_ = 0;

    // Vertices inside the near sensor range.
    std::size_t near_nodes_ = 0;

    // Vertices inside the wider near range.
    std::size_t wide_nodes_ = 0;

    // Vertices whose surrounding terrain has been observed.
    std::size_t covered_nodes_ = 0;
    
    // Vertices whose position and direction filters have settled.
    std::size_t finalized_nodes_ = 0;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_GRAPH_UPDATE_STATISTICS_HPP_
