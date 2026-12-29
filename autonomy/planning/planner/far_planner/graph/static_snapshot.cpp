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
 * @file static_snapshot.cpp
 * @brief Per-instance snapshot of original FAR process-wide graph, contour, and map state
 *        (implementation).
 */

#include "autonomy/planning/planner/far_planner/graph/static_snapshot.hpp"

#include <utility>

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
namespace {

/**
 * @brief Allocate an empty terrain kd-tree with unsorted neighbor results.
 * @return Newly constructed kd-tree used before the first Restore().
 */
pcl::KdTreeFLANN<pcl::PointXYZI>::Ptr MakeTree() {
    auto tree = pcl::KdTreeFLANN<pcl::PointXYZI>::Ptr(
        new pcl::KdTreeFLANN<pcl::PointXYZI>());
    tree->setSortedResults(false);
    return tree;
}

}  // namespace

std::recursive_mutex& RuntimeMutex() {
    static std::recursive_mutex mutex;
    return mutex;
}

StaticSnapshot::StaticSnapshot()
    : kdtree_terrain_clould_(MakeTree()) {}

void StaticSnapshot::Capture() {
    SwapWithStatics();
}

void StaticSnapshot::Restore() {
    SwapWithStatics();
}

void StaticSnapshot::SwapWithStatics() {
    std::swap(graph_params_, DynamicGraph::graph_params_);
    std::swap(id_tracker_, DynamicGraph::id_tracker_);
    global_graph_nodes_.swap(DynamicGraph::global_graph_nodes_);
    node_index_map_.swap(DynamicGraph::node_index_map_);
    out_of_range_contour_map_.swap(DynamicGraph::out_of_range_contour_map_);

    polygon_contour_nodes_.swap(ContourGraph::polygon_contour_nodes);
    contour_graph_.swap(ContourGraph::contour_graph);
    contour_polygons_.swap(ContourGraph::contour_polygons);
    global_contour_.swap(ContourGraph::global_contour);
    unmatched_contour_.swap(ContourGraph::unmatched_contour);
    inactive_contour_.swap(ContourGraph::inactive_contour);
    boundary_contour_.swap(ContourGraph::boundary_contour);
    local_boundary_.swap(ContourGraph::local_boundary);
    global_contour_set_.swap(ContourGraph::global_contour_set_);
    boundary_contour_set_.swap(ContourGraph::boundary_contour_set_);

    kdtree_terrain_clould_.swap(MapHandler::kdtree_terrain_clould_);
    terrain_grid_occupy_list_.swap(MapHandler::terrain_grid_occupy_list_);
    terrain_grid_traverse_list_.swap(MapHandler::terrain_grid_traverse_list_);
    neighbor_obs_indices_.swap(MapHandler::neighbor_obs_indices_);
    extend_obs_indices_.swap(MapHandler::extend_obs_indices_);
    world_free_cloud_grid_.swap(MapHandler::world_free_cloud_grid_);
    world_obs_cloud_grid_.swap(MapHandler::world_obs_cloud_grid_);
    terrain_height_grid_.swap(MapHandler::terrain_height_grid_);
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
