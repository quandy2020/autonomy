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
 * @file static_snapshot.hpp
 * @brief Per-instance snapshot of original FAR process-wide graph, contour, and map state.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_GRAPH_STATIC_SNAPSHOT_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_GRAPH_STATIC_SNAPSHOT_HPP_

#include <memory>
#include <mutex>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "autonomy/planning/planner/far_planner/contour/contour_graph.hpp"
#include "autonomy/planning/planner/far_planner/graph/dynamic_graph.hpp"
#include "autonomy/planning/planner/far_planner/perception/map_handler.hpp"
#include "autonomy/planning/planner/far_planner/common/grid.hpp"
#include "autonomy/planning/planner/far_planner/common/navigation_node.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::StaticSnapshot
 * @brief Owns one Scheduler's copy of process-wide graph, contour, and map statics.
 *
 * Capture() and Restore() swap this snapshot with the process-wide statics,
 * so an instance switch is O(1) in container size. PlannerContext stays on
 * Scheduler and is selected with PlannerContext::Bind. Callers must hold
 * RuntimeMutex() while capturing or restoring.
 */
class StaticSnapshot {
public:
    /**
     * @brief Allocate empty map kd-tree storage used before the first Restore.
     *
     * The constructor builds an empty terrain kd-tree so the first swap has a
     * valid MapHandler tree to exchange. Other containers start empty.
     */
    StaticSnapshot();

    /**
     * @brief Swap live process-wide statics into this snapshot.
     *
     * After the call, DynamicGraph, ContourGraph, and MapHandler statics hold
     * whatever this snapshot previously stored, and this snapshot holds the
     * live state that was just captured. EnterRuntime() captures the previous
     * Scheduler before restoring the next one.
     */
    void Capture();

    /**
     * @brief Swap this snapshot back into the process-wide statics.
     *
     * After the call, the live FAR modules see this instance's graph, contour,
     * and map state. The first Restore() of a new instance installs the empty
     * constructor state so Initialize() can fill the statics.
     */
    void Restore();

private:
    /**
     * @brief Exchange every captured field with the matching process-wide static.
     *
     * Swaps DynamicGraph parameters, id tracker, vertex list, id map, and
     * out-of-range contour map; ContourGraph polygons, segments, and contour
     * sets; and MapHandler terrain tree, occupancy lists, and world grids.
     * Capture() and Restore() both call this helper because a swap is its own
     * inverse.
     */
    void SwapWithStatics();

    // Vote, filter, and frontier thresholds.
    ParameterHandler graph_params_;
    // Next unique vertex id.
    std::size_t id_tracker_ = 0;
    // All live navigation vertices.
    std::vector<NavigationNode::SharedPtr> global_graph_nodes_;
    // Vertex lookup by id.
    std::unordered_map<std::size_t, NavigationNode::SharedPtr> node_index_map_;
    // Out-of-range contour vertices, remaining lifetime, and reached neighbors.
    std::unordered_map<NavigationNode::SharedPtr,
                       std::pair<int, std::unordered_set<NavigationNode::SharedPtr>>>
        out_of_range_contour_map_;

    // Contour vertices that currently bound a polygon.
    std::vector<ContourNode::SharedPtr> polygon_contour_nodes_;
    // Live contour graph vertices.
    std::vector<ContourNode::SharedPtr> contour_graph_;
    // Extracted contour polygons.
    std::vector<Polygon::SharedPtr> contour_polygons_;
    // Global contour segments.
    std::vector<std::pair<Point3D, Point3D>> global_contour_;
    // Contour segments that have not been matched to the navigation graph.
    std::vector<std::pair<Point3D, Point3D>> unmatched_contour_;
    // Inactive contour segments.
    std::vector<std::pair<Point3D, Point3D>> inactive_contour_;
    // Local-map boundary segments.
    std::vector<std::pair<Point3D, Point3D>> boundary_contour_;
    // Local boundary segments around the robot.
    std::vector<std::pair<Point3D, Point3D>> local_boundary_;
    // Global contour edges keyed by navigation-vertex pair.
    std::unordered_set<std::pair<NavigationNode::SharedPtr, NavigationNode::SharedPtr>,
                       NavigationEdgeHash>
        global_contour_set_;
    // Boundary contour edges keyed by navigation-vertex pair.
    std::unordered_set<std::pair<NavigationNode::SharedPtr, NavigationNode::SharedPtr>,
                       NavigationEdgeHash>
        boundary_contour_set_;

    // Terrain kd-tree. Original FAR spelling `clould` is kept for MapHandler对照.
    pcl::KdTreeFLANN<pcl::PointXYZI>::Ptr kdtree_terrain_clould_;
    // Occupied terrain-grid indices.
    std::vector<int> terrain_grid_occupy_list_;
    // Traversable terrain-grid indices.
    std::vector<int> terrain_grid_traverse_list_;
    // Neighbor obstacle cell indices.
    std::unordered_set<int> neighbor_obs_indices_;
    // Inflated obstacle cell indices.
    std::unordered_set<int> extend_obs_indices_;
    // World free-space clouds stored by grid cell.
    std::unique_ptr<Grid<pcl::PointCloud<pcl::PointXYZI>::Ptr>> world_free_cloud_grid_;
    // World obstacle clouds stored by grid cell.
    std::unique_ptr<Grid<pcl::PointCloud<pcl::PointXYZI>::Ptr>> world_obs_cloud_grid_;
    // Terrain height samples stored by grid cell.
    std::unique_ptr<Grid<std::vector<float>>> terrain_height_grid_;
};

/**
 * @brief Process-wide recursive lock that serializes Scheduler runtime entry.
 *
 * Nested EnterRuntime() calls from the same thread are allowed. The mutex is
 * created on first use and lives for the process.
 *
 * @return Mutex used by EnterRuntime / LeaveRuntime.
 */
std::recursive_mutex& RuntimeMutex();

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_GRAPH_STATIC_SNAPSHOT_HPP_
