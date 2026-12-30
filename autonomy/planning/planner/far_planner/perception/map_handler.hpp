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
 * @file map_handler.hpp
 * @brief World cloud grids, terrain height, and local occupancy for FAR.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_MAP_HANDLER_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_MAP_HANDLER_HPP_

#include <memory>
#include <unordered_set>
#include <vector>

#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "autonomy/planning/planner/far_planner/common/cloud_operations.hpp"
#include "autonomy/planning/planner/far_planner/common/contour_node.hpp"
#include "autonomy/planning/planner/far_planner/common/geometry.hpp"
#include "autonomy/planning/planner/far_planner/common/grid.hpp"
#include "autonomy/planning/planner/far_planner/common/navigation_node.hpp"
#include "autonomy/planning/planner/far_planner/common/node_query.hpp"
#include "autonomy/planning/planner/far_planner/common/planner_context.hpp"
#include "autonomy/planning/planner/far_planner/perception/map_handler_params.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @brief Free-space or obstacle cloud stored in the world grid.
 */
enum CloudType {
    kFreeCloud = 0,      ///< Traversable free-space returns.
    kObstacleCloud = 1   ///< Obstacle returns.
};

class StaticSnapshot;

/**
 * @class autonomy::planning::planner::far_planner::MapHandler
 * @brief Sliding world grids of free and obstacle clouds plus a local terrain
 *        height map.
 *
 * Process-wide statics hold the live grids so original FAR modules can share
 * them. StaticSnapshot swaps those statics when Scheduler instances switch.
 */
class MapHandler {
    friend class StaticSnapshot;

public:
    /**
     * @brief Construct an idle map handler; call Initialize() before updates.
     */
    MapHandler() = default;

    /**
     * @brief Destroy the map handler.
     *
     * Process-wide statics are not cleared here.
     */
    ~MapHandler() = default;

    /**
     * @brief Allocate world cloud grids, the terrain height grid, and the kd-tree.
     *
     * Neighbor window sizes are forced odd so the robot cell stays centered.
     *
     * @param[in] params Sensor range, cell size, and grid extents.
     */
    void Initialize(const MapHandlerParams& params);

    /**
     * @brief Place the world cloud grids around the first robot pose.
     *
     * The origin is shifted so the robot sits at the grid center. Vertical
     * origin is lowered by vehicle height so z is measured from the ground.
     *
     * @param[in] robot_position First robot position in the world frame.
     */
    void SetMapOrigin(const Point3D& robot_position);

    /**
     * @brief Refresh neighbor cell indices around the current robot pose.
     *
     * Also recenters the terrain height grid. The first call initializes the
     * world grid origin.
     *
     * @param[in] odometry_position Current robot position in the world frame.
     */
    void UpdateRobotPosition(const Point3D& odometry_position);

    /**
     * @brief Snap active local navigation vertices onto the terrain surface.
     *
     * Boundary, free-navigation, inactive, and outside-goal vertices are
     * skipped. Height is written into the latest position-filter sample when
     * a history exists.
     *
     * @param[in] nodes Live navigation vertices.
     */
    void AdjustNodesHeight(const std::vector<NavigationNode::SharedPtr>& nodes);

    /**
     * @brief Snap contour vertices onto the terrain surface and clamp height.
     *
     * @param[in] contour_nodes Live contour vertices.
     */
    void AdjustContourNodeHeight(const std::vector<ContourNode::SharedPtr>& contour_nodes);

    /**
     * @brief Terrain height stored at a query position.
     *
     * Looks up the local height grid first. When @p is_search is true and the
     * cell has not been traversed, the nearest kd-tree sample is returned.
     *
     * @param[in] point Query position.
     * @param[out] is_matched True when a traversed terrain cell was found.
     * @param[in] is_search True to fall back to the terrain kd-tree.
     * @return Terrain height, or the query z when no sample is available.
     */
    static float TerrainHeightOfPoint(const Point3D& point, bool& is_matched, bool is_search);

    /**
     * @brief True if a navigation vertex sits in a neighboring obstacle cell.
     *
     * The query height is lowered by vehicle height so the cell is measured
     * on the terrain surface.
     *
     * @param[in] point Navigation-vertex position.
     * @param[in] is_extend True to test the inflated neighbor set.
     * @return true when the cell belongs to the requested neighbor set.
     */
    static bool IsNavPointOnTerrainNeighbor(const Point3D& point, bool is_extend);

    /**
     * @brief Terrain height of the nearest free-space cell above or below a vertex.
     *
     * Searches downward and upward from the vertex cell and returns the closer
     * associated height.
     *
     * @param[in] point Navigation-vertex position.
     * @param[out] is_associated True when a free-space cell was found.
     * @return Associated terrain height, or the query height minus vehicle height.
     */
    static float NearestTerrainHeightOfNavPoint(const Point3D& point, bool& is_associated);

    /**
     * @brief Average, minimum, and maximum terrain height inside a radius.
     *
     * Terrain samples store height in intensity. Search buffers are reused
     * across calls on the same thread.
     *
     * @tparam Position Type with CoordinateX / CoordinateY / CoordinateZ.
     * @param[in] point Query position.
     * @param[in] radius Search radius.
     * @param[out] min_height Minimum terrain height in the radius.
     * @param[out] max_height Maximum terrain height in the radius.
     * @param[out] is_matched True when at least one terrain sample was found.
     * @return Average terrain height, or the query z when the search is empty.
     */
    template <typename Position>
    static inline float NearestHeightOfRadius(const Position& point, float radius,
                                              float& min_height, float& max_height,
                                              bool& is_matched) {
        thread_local std::vector<int> indices;
        thread_local std::vector<float> distances;
        pcl::PointXYZI pcl_point;
        pcl_point.x = Point3D::CoordinateX(point);
        pcl_point.y = Point3D::CoordinateY(point);
        pcl_point.z = 0.0f;
        pcl_point.intensity = 0.0f;
        min_height = max_height = Point3D::CoordinateZ(point);
        is_matched = false;
        if (!kdtree_terrain_clould_ || !kdtree_terrain_clould_->getInputCloud() ||
            kdtree_terrain_clould_->getInputCloud()->empty()) {
            return min_height;
        }
        if (kdtree_terrain_clould_->radiusSearch(pcl_point, radius, indices, distances) > 0) {
            const auto& terrain_points = kdtree_terrain_clould_->getInputCloud()->points;
            float average_height = terrain_points[indices[0]].intensity;
            min_height = max_height = average_height;
            for (std::size_t i = 1; i < indices.size(); ++i) {
                const float height = terrain_points[indices[i]].intensity;
                if (height < min_height) min_height = height;
                if (height > max_height) max_height = height;
                average_height += height;
            }
            average_height /= static_cast<float>(indices.size());
            is_matched = true;
            return average_height;
        }
        return Point3D::CoordinateZ(point);
    }

    /**
     * @brief Insert obstacle returns into neighboring world cells and filter them.
     *
     * Points outside the neighbor window are dropped. @p obstacle_cloud is
     * replaced with the accepted in-range points.
     *
     * @param[in,out] obstacle_cloud Incoming obstacle cloud; overwritten with
     *                the points that landed in neighboring cells.
     */
    void UpdateObstacleCloudGrid(const pcl::PointCloud<pcl::PointXYZI>::Ptr& obstacle_cloud);

    /**
     * @brief Insert free-space returns into the world grid and filter modified cells.
     *
     * @param[in] free_cloud Incoming free-space cloud.
     */
    void UpdateFreeCloudGrid(const pcl::PointCloud<pcl::PointXYZI>::Ptr& free_cloud);

    /**
     * @brief Rebuild the local terrain height map from surrounding free space.
     *
     * Filters a copy of @p free_cloud, inflates samples onto neighboring
     * height cells, flood-fills traversable cells from the robot, then
     * rebuilds the terrain kd-tree and trims obstacle neighbor indices.
     *
     * @param[in] free_cloud Surrounding free-space cloud.
     * @param[out] terrain_height_cloud Traversable terrain samples.
     */
    void UpdateTerrainHeightGrid(const pcl::PointCloud<pcl::PointXYZI>::Ptr& free_cloud,
                                 const pcl::PointCloud<pcl::PointXYZI>::Ptr& terrain_height_cloud);

    /**
     * @brief Concatenate obstacle clouds from neighboring cells.
     *
     * @param[out] obstacle_cloud Surrounding obstacle cloud.
     */
    void GetSurroundObstacleCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& obstacle_cloud);

    /**
     * @brief Concatenate free-space clouds from neighboring cells.
     *
     * @param[out] free_cloud Surrounding free-space cloud.
     */
    void GetSurroundFreeCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& free_cloud);

    /**
     * @brief Concatenate free or obstacle clouds around a query cell.
     *
     * @param[in] center Query position.
     * @param[out] cloud_out Concatenated cloud.
     * @param[in] type Free-space or obstacle cloud.
     * @param[in] is_large True to include the 3x3 horizontal neighborhood.
     */
    void GetCloudOfPoint(const Point3D& center,
                         const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud_out,
                         CloudType type,
                         bool is_large);

    /**
     * @brief Centers of neighboring cells that have been visited.
     *
     * @param[out] neighbor_centers Visited neighbor cell centers.
     */
    void GetNeighborCellCenters(std::vector<Point3D>& neighbor_centers);

    /**
     * @brief Centers of every visited world-grid cell.
     *
     * @param[out] occupancy_centers Visited cell centers.
     */
    void GetOccupancyCellCenters(std::vector<Point3D>& occupancy_centers);

    /**
     * @brief Remove obstacle points that overlap a dynamic-obstacle cloud.
     *
     * @param[in] obstacle_cloud Dynamic obstacle points to subtract.
     */
    void RemoveObstacleCloudFromGrid(const pcl::PointCloud<pcl::PointXYZI>::Ptr& obstacle_cloud);

    /**
     * @brief Clear every world-grid cloud and visited flag.
     */
    void ResetGridMapCloud();

    /**
     * @brief Clear neighboring obstacle cells along the ray from the robot.
     *
     * Used when a goal or waypoint should punch a corridor through stale
     * obstacle cells.
     *
     * @param[in] point Far end of the clearing ray.
     */
    void ClearObstacleCellThroughPosition(const Point3D& point);

private:
    /**
     * @brief Nearest terrain height and squared planar distance.
     *
     * @tparam Position Type with CoordinateX / CoordinateY / CoordinateZ.
     * @param[in] point Query position.
     * @param[out] distance_squared Squared kd-tree distance, or infinity.
     * @return Nearest terrain height, or the query z when the tree is empty.
     */
    template <typename Position>
    static inline float NearestHeightOfPoint(const Position& point, float& distance_squared) {
        thread_local std::vector<int> indices(1);
        thread_local std::vector<float> distances(1);
        pcl::PointXYZI pcl_point;
        distance_squared = PlannerContext::Active().kInfinity;
        pcl_point.x = Point3D::CoordinateX(point);
        pcl_point.y = Point3D::CoordinateY(point);
        pcl_point.z = 0.0f;
        pcl_point.intensity = 0.0f;
        if (!kdtree_terrain_clould_ || !kdtree_terrain_clould_->getInputCloud() ||
            kdtree_terrain_clould_->getInputCloud()->empty()) {
            return Point3D::CoordinateZ(point);
        }
        if (kdtree_terrain_clould_->nearestKSearch(pcl_point, 1, indices, distances) > 0) {
            pcl_point = kdtree_terrain_clould_->getInputCloud()->points[indices[0]];
            distance_squared = distances[0];
            return pcl_point.intensity;
        }
        return Point3D::CoordinateZ(point);
    }

    /**
     * @brief Recenter the terrain height grid on the robot.
     * @param[in] robot_position Current robot position.
     */
    void SetTerrainHeightGridOrigin(const Point3D& robot_position);

    /**
     * @brief Flood-fill traversable terrain cells from the robot.
     * @param[out] terrain_height_cloud Traversable terrain samples.
     */
    void TraversableAnalysis(const pcl::PointCloud<pcl::PointXYZI>::Ptr& terrain_height_cloud);

    /**
     * @brief Copy terrain samples into a z=0 cloud whose intensity stores height.
     * @param[in] terrain_reference Terrain samples with height in z.
     * @param[out] terrain_flat Flattened cloud used by the kd-tree.
     */
    inline void AssignFlatTerrainCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& terrain_reference,
                                       pcl::PointCloud<pcl::PointXYZI>::Ptr& terrain_flat) {
        const int count = static_cast<int>(terrain_reference->size());
        terrain_flat->resize(count);
        for (int i = 0; i < count; ++i) {
            pcl::PointXYZI pcl_point = terrain_reference->points[i];
            pcl_point.intensity = pcl_point.z;
            pcl_point.z = 0.0f;
            terrain_flat->points[i] = pcl_point;
        }
    }

    /**
     * @brief Collect the (2n+1)x(2n+1) horizontal neighborhood of a cell.
     * @param[in] center Center subscript.
     * @param[out] subscripts Neighbor subscripts, including the center.
     * @param[in] radius Neighborhood radius in cells.
     */
    inline void Expansion2D(const Eigen::Vector3i& center, std::vector<Eigen::Vector3i>& subscripts,
                            int radius) {
        subscripts.clear();
        subscripts.reserve(static_cast<std::size_t>((2 * radius + 1) * (2 * radius + 1)));
        for (int ix = -radius; ix <= radius; ++ix) {
            for (int iy = -radius; iy <= radius; ++iy) {
                Eigen::Vector3i subscript = center;
                subscript.x() += ix;
                subscript.y() += iy;
                subscripts.push_back(subscript);
            }
        }
    }

    /**
     * @brief Keep neighbor obstacle cells whose height overlaps local terrain.
     * @param[in,out] neighbor_obstacle Neighbor obstacle indices to trim.
     * @param[out] extend_terrain_obstacle Inflated neighbor obstacle indices.
     */
    void ObstacleNeighborCloudWithTerrain(std::unordered_set<int>& neighbor_obstacle,
                                          std::unordered_set<int>& extend_terrain_obstacle);

    MapHandlerParams map_params_;
    int neighbor_length_count_ = 0;
    int neighbor_height_count_ = 0;
    Eigen::Vector3i robot_cell_subscript_ = Eigen::Vector3i::Zero();
    int inflate_size_ = 1;
    bool is_init_ = false;
    pcl::PointCloud<pcl::PointXYZI>::Ptr flat_terrain_cloud_;
    static pcl::KdTreeFLANN<pcl::PointXYZI>::Ptr kdtree_terrain_clould_;

    std::unordered_set<int> neighbor_free_indices_;
    static std::unordered_set<int> neighbor_obs_indices_;
    static std::unordered_set<int> extend_obs_indices_;

    std::vector<int> global_visited_indices_;
    std::vector<int> obstacle_modified_list_;
    std::vector<int> free_modified_list_;
    std::vector<int> remove_check_list_;
    static std::vector<int> terrain_grid_occupy_list_;
    static std::vector<int> terrain_grid_traverse_list_;

    static std::unique_ptr<Grid<pcl::PointCloud<pcl::PointXYZI>::Ptr>> world_free_cloud_grid_;
    static std::unique_ptr<Grid<pcl::PointCloud<pcl::PointXYZI>::Ptr>> world_obs_cloud_grid_;
    static std::unique_ptr<Grid<std::vector<float>>> terrain_height_grid_;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_MAP_HANDLER_HPP_
