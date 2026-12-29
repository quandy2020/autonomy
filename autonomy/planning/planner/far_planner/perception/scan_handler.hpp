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
 * @file scan_handler.hpp
 * @brief Local scan voxel grid used to extract dynamic obstacles.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_SCAN_HANDLER_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_SCAN_HANDLER_HPP_

#include <cmath>
#include <memory>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "autonomy/planning/planner/far_planner/common/grid.hpp"
#include "autonomy/planning/planner/far_planner/common/planner_context.hpp"
#include "autonomy/planning/planner/far_planner/perception/scan_handler_params.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @brief Bit flags stored in each scan voxel.
 */
enum GridStatus {
    kScan = 0,      ///< Voxel contains a current scan return.
    kObstacle = 1,  ///< Voxel contains a surrounding obstacle return.
    kRay = 2        ///< Voxel lies on a free ray from the robot.
};

/**
 * @class autonomy::planning::planner::far_planner::ScanHandler
 * @brief Robot-centered voxel grid that marks scan hits, obstacle cells, and
 *        free rays.
 *
 * Dynamic obstacles are surrounding obstacle points whose voxel currently
 * holds the ray bit and therefore lies in recently observed free space.
 */
class ScanHandler {
public:
    /**
     * @brief Construct an idle scan handler; call Initialize() before updates.
     */
    ScanHandler() = default;

    /**
     * @brief Destroy the scan handler.
     */
    ~ScanHandler() = default;

    /**
     * @brief Allocate the robot-centered voxel grid.
     *
     * Horizontal and vertical sizes are forced odd so the robot stays in the
     * center cell.
     *
     * @param[in] params Terrain range, voxel size, and ceiling height.
     */
    void Initialize(const ScanHandlerParams& params);

    /**
     * @brief Recenter the voxel grid on the current robot pose.
     *
     * @param[in] robot_position Current robot position in the world frame.
     */
    void UpdateRobotPosition(const Point3D& robot_position);

    /**
     * @brief Mark inflated scan hits and free rays from the current scan.
     *
     * Free-space returns are removed from a copy of the scan before hits are
     * inflated by the lidar angular resolution. Rays are then traced from the
     * robot through every original scan point.
     *
     * @param[in] scan_cloud Current scan returns.
     * @param[in] free_cloud Current free-space returns.
     */
    void SetCurrentScanCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& scan_cloud,
                             const pcl::PointCloud<pcl::PointXYZI>::Ptr& free_cloud);

    /**
     * @brief Mark surrounding obstacle voxels.
     *
     * @param[in] obstacle_cloud Surrounding obstacle cloud. Filtered in place
     *            when @p is_filter_cloud is true.
     * @param[in] is_filter_cloud True to voxel-filter the obstacle cloud first.
     */
    void SetSurroundObstacleCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& obstacle_cloud,
                                  bool is_filter_cloud = false);

    /**
     * @brief Collect obstacle points whose voxels currently hold the ray bit.
     *
     * @param[in] cloud Obstacle points to classify.
     * @param[out] dynamic_obstacle_cloud Points that lie in free-ray voxels.
     */
    void ExtractDynamicObstacleCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud,
                                     const pcl::PointCloud<pcl::PointXYZI>::Ptr& dynamic_obstacle_cloud);

    /**
     * @brief Export voxel centers that hold a requested status bit.
     *
     * @param[out] cloud_out Voxel centers matching @p type.
     * @param[in] type Scan, obstacle, or ray status to extract.
     */
    void ExtractGridCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud_out, GridStatus type);

    /**
     * @brief Clear every voxel back to the empty bit.
     */
    void ReinitializeGrids();

private:
    /**
     * @brief Convert a linear voxel index to a PCL point at the cell center.
     * @param[in] index Linear voxel index.
     * @return Cell-center point.
     */
    inline pcl::PointXYZI IndexToPclPoint(int index) const {
        pcl::PointXYZI pcl_point;
        const Eigen::Vector3d position = voxel_grids_->IndexToPosition(index);
        pcl_point.x = static_cast<float>(position.x());
        pcl_point.y = static_cast<float>(position.y());
        pcl_point.z = static_cast<float>(position.z());
        return pcl_point;
    }

    /**
     * @brief Place the voxel grid origin from the first robot pose.
     * @param[in] robot_position Robot position used as the grid center.
     */
    void SetMapOrigin(const Point3D& robot_position);

    /**
     * @brief Trace a free ray from the robot to a scan voxel.
     *
     * The ray stops at the first scan-hit voxel or when it leaves the grid.
     *
     * @param[in] point_subscript Scan-hit subscript.
     */
    void SetRayCloud(const Eigen::Vector3i& point_subscript);

    ScanHandlerParams scan_params_;
    Eigen::Vector3i center_subscript_ = Eigen::Vector3i::Zero();
    int row_count_ = 0;
    int column_count_ = 0;
    int level_count_ = 0;
    bool is_grids_init_ = false;
    pcl::PointXYZI center_point_;
    // VLP-16 vertical resolution is 2 degrees.
    static constexpr float kVerticalAngularResolution = 2.0f / 180.0f * static_cast<float>(M_PI);
    // VLP-16 horizontal resolution is 0.5 degrees.
    static constexpr float kHorizontalAngularResolution = 0.5f / 180.0f * static_cast<float>(M_PI);
    std::unique_ptr<Grid<char>> voxel_grids_;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_SCAN_HANDLER_HPP_
