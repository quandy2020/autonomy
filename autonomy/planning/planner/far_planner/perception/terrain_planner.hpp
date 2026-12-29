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
 * @file terrain_planner.hpp
 * @brief Local A* planner on the inflated terrain occupancy grid.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_TERRAIN_PLANNER_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_TERRAIN_PLANNER_HPP_

#include <memory>
#include <vector>

#include "autonomy/planning/planner/far_planner/common/grid.hpp"
#include "autonomy/planning/planner/far_planner/common/planner_context.hpp"
#include "autonomy/planning/planner/far_planner/perception/terrain_node.hpp"
#include "autonomy/planning/planner/far_planner/perception/terrain_planner_params.hpp"
#include "autonomy/planning/planner/far_planner/visualizer/dp_visualizer.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::TerrainPlanner
 * @brief Local A* search that rechecks trajectory edges between internavigation
 *        waypoints.
 *
 * The grid is recentered on the current internavigation waypoint. Obstacle
 * returns are inflated, then PlanPathFromPointToPoint() searches an 8-connected
 * neighborhood restricted to a cylinder around the query segment.
 */
class TerrainPlanner {
public:
    /**
     * @brief Construct an idle terrain planner; call Initialize() before use.
     */
    TerrainPlanner() = default;

    /**
     * @brief Destroy the terrain planner.
     */
    ~TerrainPlanner() = default;

    /**
     * @brief Allocate the local terrain grid and its search nodes.
     *
     * Grid size covers twice the local plan range plus the search radius.
     *
     * @param[in] params Voxel size, search radius, and inflate size.
     */
    void Initialize(const TerrainPlannerParams& params);

    /**
     * @brief Recenter the terrain grid on an internavigation waypoint.
     *
     * Resets cell positions and occupancy. A null node is ignored.
     *
     * @param[in] node Current internavigation waypoint.
     */
    void UpdateCenterNode(const NavigationNode::SharedPtr& node);

    /**
     * @brief Inflate local obstacle returns onto the terrain grid.
     *
     * @param[in] obstacle_cloud Local terrain obstacle cloud.
     */
    void SetLocalTerrainObstacleCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& obstacle_cloud);

    /**
     * @brief Search a local path between two world positions.
     *
     * Both endpoints must lie inside the current grid. The search is limited
     * to a cylinder of Radius() around the query segment, with extra axial
     * clearance from PlannerContext.
     *
     * @param[in] from_point Start position.
     * @param[in] to_point Goal position.
     * @param[out] path Cell-center path from start to goal.
     * @return true when a path was found.
     */
    bool PlanPathFromPointToPoint(const Point3D& from_point, const Point3D& to_point,
                                  std::vector<Point3D>& path);

    /**
     * @brief Search a local path between two navigation vertices.
     *
     * @param[in] from_node Start vertex.
     * @param[in] to_node Goal vertex.
     * @param[out] path Cell-center path from start to goal.
     * @return true when a path was found.
     */
    inline bool PlanPathFromNodeToNode(const NavigationNode::SharedPtr& from_node,
                                       const NavigationNode::SharedPtr& to_node,
                                       std::vector<Point3D>& path) {
        return PlanPathFromPointToPoint(from_node->position, to_node->position, path);
    }

    /**
     * @brief True if the query position lands in an occupied terrain cell.
     *
     * Returns false before the grid has been recentered.
     *
     * @param[in] point Query position.
     * @return true when the corresponding cell is occupied.
     */
    inline bool IsPointOccupied(const Point3D& point) {
        if (!is_grids_init_) return false;
        const Eigen::Vector3i subscript =
            terrain_grids_->PositionToSubscript(point.x(), point.y(), center_position_.z());
        return terrain_grids_->InRange(subscript) && terrain_grids_->GetCell(subscript)->is_occupied;
    }

    /**
     * @brief Publish the paths collected since the last call, then clear them.
     */
    void VisualPaths();

private:
    /**
     * @brief Walk parent pointers from the goal back to the start.
     * @param[in] end_node Goal search node.
     * @param[out] path Reconstructed path in start-to-goal order.
     */
    void ExtractPath(const std::shared_ptr<TerrainNode>& end_node, std::vector<Point3D>& path);

    /**
     * @brief Euclidean distance between two terrain nodes.
     * @param[in] left First node.
     * @param[in] right Second node.
     * @return Planar-capable 3D distance.
     */
    inline float EuclideanCost(const std::shared_ptr<TerrainNode>& left,
                               const std::shared_ptr<TerrainNode>& right) const {
        return (left->position - right->position).Norm();
    }

    /**
     * @brief Allocate one TerrainNode per grid cell.
     */
    inline void AllocateGridNodes() {
        for (int i = 0; i < terrain_grids_->GetCellNumber(); ++i) {
            terrain_grids_->GetCell(i) = std::make_shared<TerrainNode>();
            terrain_grids_->GetCell(i)->id = i;
        }
    }

    /**
     * @brief Clear occupancy of every terrain cell.
     */
    inline void ResetGridsOccupancy() {
        if (!is_grids_init_) return;
        for (int i = 0; i < terrain_grids_->GetCellNumber(); ++i) {
            terrain_grids_->GetCell(i)->is_occupied = false;
        }
    }

    /**
     * @brief Refresh every cell position from the current grid origin.
     */
    inline void ResetGridsPositions() {
        if (!is_grids_init_) return;
        for (int i = 0; i < terrain_grids_->GetCellNumber(); ++i) {
            terrain_grids_->GetCell(i)->position = Point3D(terrain_grids_->IndexToPosition(i));
        }
    }

    /**
     * @brief Reset A* scores and parent pointers.
     */
    inline void ResetGridsPlanStatus() {
        if (!is_grids_init_) return;
        const float infinity = PlannerContext::Active().kInfinity;
        for (int i = 0; i < terrain_grids_->GetCellNumber(); ++i) {
            terrain_grids_->GetCell(i)->f_score = infinity;
            terrain_grids_->GetCell(i)->graph_score = infinity;
            terrain_grids_->GetCell(i)->parent = nullptr;
        }
    }

    TerrainPlannerParams params_;
    int row_count_ = 0;
    int column_count_ = 0;
    bool is_grids_init_ = false;
    NavigationNode::SharedPtr center_node_ = nullptr;
    Point3D center_position_;
    std::vector<std::vector<Point3D>> visualization_paths_;
    std::unique_ptr<Grid<std::shared_ptr<TerrainNode>>> terrain_grids_;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_TERRAIN_PLANNER_HPP_
