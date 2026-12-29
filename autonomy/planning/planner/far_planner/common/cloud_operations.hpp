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
 * @file cloud_operations.hpp
 * @brief PCL cloud filtering, stacking, conversion, and frame transforms.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_CLOUD_OPERATIONS_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_CLOUD_OPERATIONS_HPP_

#include <memory>
#include <string>

#include <Eigen/Core>
#include <pcl/PointIndices.h>

#include "autonomy/planning/planner/far_planner/common/planner_context.hpp"
#include "autonomy/transform/buffer.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::CloudOperations
 * @brief PCL cloud filtering, stacking, conversion, and frame transforms.
 */
class CloudOperations {
public:
    CloudOperations() = delete;

    /**
     * @brief Voxel-downsample `cloud` in place with an isotropic leaf.
     * @param[in,out] cloud Cloud to filter.
     * @param[in] leaf_size Isotropic voxel size.
     */
    static void FilterCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud, float leaf_size);

    /**
     * @brief Voxel-downsample `cloud` in place with a per-axis leaf.
     * @param[in,out] cloud Cloud to filter.
     * @param[in] leaf_size Per-axis voxel size.
     */
    static void FilterCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud, const Eigen::Vector3d& leaf_size);

    /**
     * @brief Drop points whose xyz is NaN or Inf, compacting in place.
     * @param[in,out] cloud Cloud to compact.
     */
    static void RemoveNonFinitePoints(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud);

    /**
     * @brief Convert Point3D to PCL PointXYZI, including intensity.
     * @param[in] point Source point.
     * @return PCL point with the same xyz and intensity.
     */
    static pcl::PointXYZI ToPclPoint(const Point3D& point);

    /**
     * @brief Mark points in `input_cloud` that are absent from `reference_cloud`.
     * @param[in,out] input_cloud Current obstacle cloud; intensity is overwritten.
     * @param[in,out] reference_cloud Previous surround cloud; intensity is overwritten.
     * @param[out] new_cloud Output new points with intensity below new_point_intensity_threshold.
     */
    static void ExtractNewObstaclePointCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& input_cloud,
                                        const pcl::PointCloud<pcl::PointXYZI>::Ptr& reference_cloud,
                                        const pcl::PointCloud<pcl::PointXYZI>::Ptr& new_cloud);

    /**
     * @brief Set every intensity to 255 if `is_high_intensity`, otherwise 0.
     * @param[in,out] cloud Cloud whose intensity is overwritten.
     * @param[in] is_high_intensity True to write 255, false to write 0.
     */
    static void ResetCloudIntensity(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud, bool is_high_intensity);

    /**
     * @brief Stamp intensity with seconds since PlannerContext::Active().system_start_time.
     * @param[in,out] cloud Cloud whose intensity is overwritten.
     */
    static void ResetCloudIntensityWithTime(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud);

    /**
     * @brief Copy points of `input_cloud` within `range` of `centroid` into `cropped_cloud`.
     * @param[in] input_cloud Source cloud.
     * @param[out] cropped_cloud Cropped output.
     * @param[in] centroid Crop center.
     * @param[in] range Crop radius.
     */
    static void CropPointCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& input_cloud,
                             const pcl::PointCloud<pcl::PointXYZI>::Ptr& cropped_cloud,
                             const Point3D& centroid,
                             float range);

    /**
     * @brief Keep points of `cloud` within `range` of `centroid`.
     * @param[in,out] cloud Cloud cropped in place.
     * @param[in] centroid Crop center.
     * @param[in] range Crop radius.
     */
    static void CropPointCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud,
                             const Point3D& centroid,
                             float range);

    /**
     * @brief Keep points whose z is within `height` of the robot.
     * @param[in,out] cloud Cloud cropped in place.
     * @param[in] height Height tolerance.
     */
    static void CropCloudWithinHeight(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud, float height);

    /**
     * @brief Axis-aligned crop of `cloud` around `center` with half-extent `crop_size`.
     * @param[in,out] cloud Cloud cropped in place.
     * @param[in] center Box center.
     * @param[in] crop_size Half-extent on each axis.
     */
    static void CropBoxCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud,
                             const Point3D& center,
                             const Point3D& crop_size);

    /**
     * @brief Drop points with fewer than `count_threshold` neighbors inside `radius`.
     * @param[in,out] cloud Cloud filtered in place.
     * @param[in] radius Neighbor search radius.
     * @param[in] count_threshold Minimum neighbor count to keep a point.
     */
    static void ClusterFilterCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud,
                                   float radius,
                                   std::size_t count_threshold);

    /**
     * @brief Translate every point of `cloud` by `translation`.
     * @param[in] translation Offset applied to xyz.
     * @param[in,out] cloud Cloud translated in place.
     */
    static void TransferCloud(const Point3D& translation, const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud);

    /**
     * @brief Convert a Point3D stack to PCL, skipping non-finite xyz.
     * @param[in] point_stack Source points.
     * @param[out] cloud Output PCL cloud.
     */
    static void ConvertCloudToPointCloud(const std::vector<Point3D>& point_stack,
                                  const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud);

    /**
     * @brief Write contour-node positions into a PCL cloud.
     * @param[in] contour_nodes Source contour vertices.
     * @param[out] cloud Output PCL cloud.
     */
    static void ConvertContourNodeStackToPointCloud(const std::vector<ContourNode::SharedPtr>& contour_nodes,
                                        const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud);

    /**
     * @brief Transform `cloud` from `from_frame_id` to `to_frame_id`.
     * Returns immediately if the cloud is empty or `transform_buffer` is null.
     * @param[in] from_frame_id Source frame.
     * @param[in] to_frame_id Target frame.
     * @param[in] transform_buffer Transform lookup.
     * @param[in,out] cloud Cloud transformed in place.
     */
    static void TransformPointCloudFrame(
        const std::string& from_frame_id,
        const std::string& to_frame_id,
        const std::shared_ptr<autonomy::transform::Buffer>& transform_buffer,
        const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud);

    /**
     * @brief Transform `point` from `from_frame_id` to `to_frame_id`.
     * Logs and leaves `point` unchanged if the TF lookup fails.
     * @param[in] from_frame_id Source frame.
     * @param[in] to_frame_id Target frame.
     * @param[in] transform_buffer Transform lookup.
     * @param[in,out] point Point transformed in place.
     */
    static void TransformPointFrame(
        const std::string& from_frame_id,
        const std::string& to_frame_id,
        const std::shared_ptr<autonomy::transform::Buffer>& transform_buffer,
        Point3D& point);

    /**
     * @brief True if both ids are empty or equal after stripping a leading '/'.
     * @param[in] current_frame Frame of the incoming sample.
     * @param[in] reference_frame Planning world frame.
     * @return true when the frames match or either id is empty.
     */
    static bool IsSameFrameId(const std::string& current_frame,
                              const std::string& reference_frame);

    /**
     * @brief Split `input_cloud` by intensity: free if intensity < free_space_intensity.
     * @param[in] input_cloud Source terrain cloud.
     * @param[out] free_cloud Free-space points.
     * @param[out] obstacle_cloud Obstacle points.
     */
    static void ExtractFreeAndObstacleCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& input_cloud,
                                       const pcl::PointCloud<pcl::PointXYZI>::Ptr& free_cloud,
                                       const pcl::PointCloud<pcl::PointXYZI>::Ptr& obstacle_cloud);

    /**
     * @brief Rebuild PlannerContext::Active().new_cloud_kd_tree_ from `new_obstacle_cloud`.
     * @param[in] new_obstacle_cloud Stacked new obstacles.
     */
    static void UpdateKdTrees(const pcl::PointCloud<pcl::PointXYZI>::Ptr& new_obstacle_cloud);

    /**
     * @brief Seed an empty tree with a dummy origin point so searches stay valid.
     * @param[in,out] cloud Cloud overwritten with a dummy origin.
     * @param[in,out] tree Tree rebuilt from `cloud`.
     */
    static void ClearKdTree(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud, const pcl::KdTreeFLANN<pcl::PointXYZI>::Ptr& tree);

    /**
     * @brief True if enough new-obstacle neighbors lie within match_distance of `point`.
     * @param[in] point Query point.
     * @param[in] is_creation True to use half of new_point_count.
     * @return true when the neighbor count exceeds the threshold.
     */
    static bool IsPointNearNewPoints(const Point3D& point, bool is_creation = false);

    /**
     * @brief Count tree neighbors of `point` inside `radius`.
     * @param[in] point Query point.
     * @param[in] radius Search radius.
     * @param[in] tree Kd-tree to search.
     * @return Neighbor count, or 0 if xyz is non-finite.
     */
    static std::size_t CountTreeNeighbors(const Point3D& point,
                                       float radius,
                                       const pcl::KdTreeFLANN<pcl::PointXYZI>::Ptr& tree);

    /**
     * @brief Count PlannerContext::Active().new_cloud_kd_tree_ neighbors of `point`.
     * @param[in] point Query point.
     * @param[in] radius Search radius.
     * @return Neighbor count in the new-obstacle tree.
     */
    static std::size_t CountNewObstacleNeighbors(const Point3D& point, float radius);

    /**
     * @brief Project `input_cloud` onto z = 0; optionally voxel-downsample.
     * @param[in] input_cloud Source cloud.
     * @param[out] flattened_cloud Flattened output.
     * @param[in] is_downsample True to voxel-filter with leaf_size.
     */
    static void FlattenPointCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& input_cloud,
                                 const pcl::PointCloud<pcl::PointXYZI>::Ptr& flattened_cloud,
                                 bool is_downsample = true);

    /**
     * @brief Inflate obstacle points on a voxel lattice, then downsample.
     * @param[in,out] obstacle_cloud Cloud inflated in place.
     * @param[in] resolution Voxel size.
     * @param[in] inflate_size Inflation radius in voxels.
     * @param[in] inflate_vertical True to inflate one extra voxel in +z/-z.
     */
    static void InflateCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& obstacle_cloud,
                             float resolution,
                             int inflate_size,
                             bool inflate_vertical);

    /**
     * @brief Points of `input_cloud` that overlap `reference_cloud` after voxel merge.
     * @param[in,out] input_cloud Source cloud; intensity is overwritten.
     * @param[in,out] reference_cloud Reference cloud; intensity is overwritten.
     * @param[out] overlap_cloud Overlapping points.
     * @param[in] margin_ratio Voxel size scale relative to leaf_size.
     */
    static void ExtractOverlapCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& input_cloud,
                                    const pcl::PointCloud<pcl::PointXYZI>::Ptr& reference_cloud,
                                    const pcl::PointCloud<pcl::PointXYZI>::Ptr& overlap_cloud,
                                    float margin_ratio = 1.0f);

    /**
     * @brief Remove points of `cloud` that overlap `reference_cloud`.
     * @param[in,out] cloud Cloud filtered in place.
     * @param[in] reference_cloud Reference overlap cloud.
     * @param[in] copy_reference True to copy `reference_cloud` before mutating intensity.
     */
    static void RemoveOverlapCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud,
                                   const pcl::PointCloud<pcl::PointXYZI>::Ptr& reference_cloud,
                                   bool copy_reference = false);

    /**
     * @brief Append `current_cloud` and drop stacked points older than `duration`.
     * @param[in,out] current_cloud Incoming cloud; intensity is stamped with time.
     * @param[in,out] stacked_cloud Time-stacked cloud.
     * @param[in] duration Lifetime in seconds.
     */
    static void StackCloudByTime(const pcl::PointCloud<pcl::PointXYZI>::Ptr& current_cloud,
                                 const pcl::PointCloud<pcl::PointXYZI>::Ptr& stacked_cloud,
                                 float duration);

    /**
     * @brief Erase the listed indices from `cloud`.
     * @param[in] outliers Indices to remove.
     * @param[in,out] cloud Cloud filtered in place.
     */
    static void RemoveIndicesFromCloud(const pcl::PointIndices::Ptr& outliers,
                                       const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud);
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_CLOUD_OPERATIONS_HPP_
