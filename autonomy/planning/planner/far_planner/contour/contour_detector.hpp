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
 * @file contour_detector.hpp
 * @brief Terrain occupancy image and contour extraction for FAR.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_CONTOUR_CONTOUR_DETECTOR_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_CONTOUR_CONTOUR_DETECTOR_HPP_

#include <cmath>
#include <memory>
#include <unordered_set>
#include <vector>

#include <opencv2/core.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "autonomy/common/macros.hpp"
#include "autonomy/planning/planner/far_planner/common/navigation_node.hpp"
#include "autonomy/planning/planner/far_planner/common/point.hpp"
#include "autonomy/planning/planner/far_planner/contour/contour_detect_params.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::ContourDetector
 * @brief Projects the surrounding obstacle cloud and extracts terrain contours.
 */
class ContourDetector {
public:
    /**
     * @brief SharedPtr / ConstSharedPtr aliases and Class::make_shared().
     */
    AUTONOMY_SMART_PTR_DEFINITIONS(ContourDetector)

    /**
     * @brief Construct an idle detector; call Initialize() before extraction.
     */
    ContourDetector() = default;

    /**
     * @brief Destroy the detector.
     */
    ~ContourDetector() = default;

    /**
     * @brief Apply parameters and allocate the occupancy image.
     * @param[in] params Detector thresholds and image sizes.
     */
    void Initialize(const ContourDetectParams& params);

    /**
     * @brief Build the terrain occupancy image and extract world-frame contours.
     * @param[in] odometry_node Current odometry vertex.
     * @param[in] surround_cloud Surrounding obstacle cloud.
     * @param[out] real_world_contour Extracted contours in the world frame.
     */
    void BuildTerrainImageAndExtractContour(
        const NavigationNode::SharedPtr& odometry_node,
        const pcl::PointCloud<pcl::PointXYZI>::Ptr& surround_cloud,
        std::vector<std::vector<Point3D>>& real_world_contour);

    /**
     * @brief Draw corners and refined contours on the resized occupancy image.
     * @param[in] image Occupancy image; unused except as the original signature.
     * @param[in] cloud Corner cloud projected onto the image.
     */
    void ShowCornerImage(const cv::Mat& image,
                         const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud);

    /**
     * @brief Current occupancy image.
     * @return Occupancy matrix in CV_32FC1.
     */
    const cv::Mat& cloud_image() const { return image_matrix_; }

private:
    /**
     * @brief Rasterize `cloud` into `image` with a 3x3 inflation.
     * @param[in] cloud Obstacle cloud.
     * @param[in,out] image Occupancy image to update.
     */
    void UpdateImageWithCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud,
                              cv::Mat& image);

    /**
     * @brief Resize, extract, and convert contours from `image`.
     * @param[in] image Occupancy image.
     * @param[out] image_contours Contours in resized image coordinates.
     * @param[out] real_world_contour Contours in the world frame.
     */
    void ExtractContourFromImage(const cv::Mat& image,
                                 std::vector<std::vector<cv::Point2f>>& image_contours,
                                 std::vector<std::vector<Point3D>>& real_world_contour);

    /**
     * @brief Find, approximate, and filter contours on the resized image.
     * @param[in] image Resized occupancy image.
     * @param[out] refined_contours Filtered image contours.
     */
    void ExtractRefinedContours(const cv::Mat& image,
                                std::vector<std::vector<cv::Point2f>>& refined_contours);

    /**
     * @brief Convert to 8-bit, upsample, and box-filter the occupancy image.
     * @param[in] image Source occupancy image.
     * @param[out] resized_image Filtered image.
     */
    void ResizeAndBlurImage(const cv::Mat& image, cv::Mat& resized_image);

    /**
     * @brief Convert resized image contours back to the world frame.
     * @param[in] image_contours Contours in resized image coordinates.
     * @param[out] real_world_contours World-frame contours.
     */
    void ConvertContoursToRealWorld(
        const std::vector<std::vector<cv::Point2f>>& image_contours,
        std::vector<std::vector<Point3D>>& real_world_contours);

    /**
     * @brief Drop contours that do not enclose the free odometry sample.
     * @param[in,out] contours Contours to filter.
     */
    void TopologyFilterContours(std::vector<std::vector<cv::Point2f>>& contours);

    /**
     * @brief Drop vertices closer than `distance_limit_` and collapse wall runs.
     * @param[in,out] contours Contours to filter.
     */
    void AdjacentDistanceFilter(std::vector<std::vector<cv::Point2f>>& contours);

    /**
     * @brief Cache odometry pose and the resized free-space sample.
     * @param[in] odometry_node Current odometry vertex.
     */
    void UpdateOdometry(const NavigationNode::SharedPtr& odometry_node);

    /**
     * @brief Convert OpenCV vertices to Point3D in the world frame.
     * @param[in] opencv_points Image vertices.
     * @param[out] points World-frame points.
     * @param[in] is_resized_image True if `opencv_points` use the resized image.
     */
    void ConvertOpenCvToPoint3D(const std::vector<cv::Point2f>& opencv_points,
                                std::vector<Point3D>& points,
                                bool is_resized_image);

    /**
     * @brief Recursively drop the previous vertex when three points form a wall.
     * @param[in] contour Contour being refined.
     * @param[in] added_point Candidate vertex.
     * @param[in,out] refined_index Write index into `contour`.
     */
    void RemoveWallConnection(const std::vector<cv::Point2f>& contour,
                              const cv::Point2f& added_point,
                              std::size_t& refined_index);

    /**
     * @brief Collect descendants of contour `high_index` in the hierarchy.
     * @param[in] hierarchy OpenCV contour hierarchy.
     * @param[in] high_index Parent contour index.
     * @param[out] internal_indices Indices to remove.
     */
    void InternalContourIndices(const std::vector<cv::Vec4i>& hierarchy,
                                std::size_t high_index,
                                std::unordered_set<int>& internal_indices);

    /**
     * @brief Collect `current_index` and its siblings / children.
     * @param[in] hierarchy OpenCV contour hierarchy.
     * @param[in] current_index Contour index to expand.
     * @param[out] remove_indices Indices to remove.
     */
    void SameAndLowerLevelIndices(const std::vector<cv::Vec4i>& hierarchy,
                                  std::size_t current_index,
                                  std::unordered_set<int>& remove_indices);

    /**
     * @brief Clamp image indices into the valid range.
     * @param[in,out] row_index Row index.
     * @param[in,out] column_index Column index.
     * @param[in] is_resized_image True to clamp against the resized image.
     */
    void ClampImageIndices(int& row_index, int& column_index, bool is_resized_image = false);

    /**
     * @brief True if the indices lie inside the image.
     * @param[in] row_index Row index.
     * @param[in] column_index Column index.
     * @param[in] is_resized_image True to test against the resized image.
     * @return true when both indices are in range.
     */
    bool IsImageIndexValid(int row_index, int column_index, bool is_resized_image = false);

    /**
     * @brief Replace `image` with a zero occupancy matrix.
     * @param[out] image Image to reset.
     */
    void ResetImage(cv::Mat& image);

    /**
     * @brief Convert an OpenCV vertex back to a world-frame Point3D.
     * @param[in] opencv_point Image vertex.
     * @param[in] center_position Image origin in the world frame.
     * @param[in] is_resized_image True if `opencv_point` uses the resized image.
     * @return World-frame point at the odometry height.
     */
    Point3D ConvertOpenCvPointToPoint3D(const cv::Point2f& opencv_point,
                                        const Point3D& center_position,
                                        bool is_resized_image = false);

    /**
     * @brief Write the occupancy image to `image_path` when saving is enabled.
     * @param[in] image Occupancy image.
     */
    void SaveCurrentImage(const cv::Mat& image);

    /**
     * @brief True if `first`, `middle`, and `added` are nearly colinear.
     * @param[in] first_point Previous-previous vertex.
     * @param[in] middle_point Previous vertex.
     * @param[in] added_point Candidate vertex.
     * @return true when the three points form a wall.
     */
    bool IsPreviousWallVertex(const cv::Point2f& first_point,
                              const cv::Point2f& middle_point,
                              const cv::Point2f& added_point);

    /**
     * @brief Convert float contours to integer contours for drawing.
     * @param[in] filtered_contours Float contours.
     * @param[out] round_contours Integer contours.
     */
    void RoundContours(const std::vector<std::vector<cv::Point2f>>& filtered_contours,
                       std::vector<std::vector<cv::Point2i>>& round_contours);

    /**
     * @brief Project a world point onto the occupancy image.
     * @tparam Point Type with CoordinateX/Y.
     * @param[in] point World point.
     * @param[in] center_position Image origin in the world frame.
     * @param[in] is_resized_image True to use the resized image.
     * @return OpenCV point (column, row).
     */
    template <typename Point>
    cv::Point2f ConvertPoint3DToOpenCv(const Point& point,
                                       const Point3D& center_position,
                                       bool is_resized_image = false) {
        cv::Point2f opencv_point;
        int row_index = 0;
        int column_index = 0;
        PointToImageIndex(point, center_position, row_index, column_index,
                              is_resized_image);
        opencv_point.x = static_cast<float>(column_index);
        opencv_point.y = static_cast<float>(row_index);
        return opencv_point;
    }

    /**
     * @brief Convert a world point to image row / column.
     * @tparam Point Type with CoordinateX/Y.
     * @param[in] position World point.
     * @param[in] center_position Image origin in the world frame.
     * @param[out] row_index Image row.
     * @param[out] column_index Image column.
     * @param[in] is_resized_image True to use the resized image.
     * @param[in] is_crop_index True to clamp the indices into the image.
     */
    template <typename Point>
    void PointToImageIndex(const Point& position,
                           const Point3D& center_position,
                           int& row_index,
                           int& column_index,
                           bool is_resized_image = false,
                           bool is_crop_index = true) {
        const float ratio = is_resized_image ? detect_params_.resize_ratio : 1.0f;
        const int center_index =
            is_resized_image ? resized_image_center_ : image_center_;
        row_index = center_index + static_cast<int>(std::round(
            (Point3D::CoordinateX(position) - center_position.x()) *
            inverse_voxel_size_ * ratio));
        column_index = center_index + static_cast<int>(std::round(
            (Point3D::CoordinateY(position) - center_position.y()) *
            inverse_voxel_size_ * ratio));
        if (is_crop_index) {
            ClampImageIndices(row_index, column_index, is_resized_image);
        }
    }

    // Latest odometry position.
    Point3D odometry_position_;
    // Free odometry sample on the resized image.
    cv::Point2f free_odometry_resized_;
    // Detector parameters.
    ContourDetectParams detect_params_;
    // Occupancy image of the surrounding obstacles.
    cv::Mat image_matrix_;
    // Resized and filtered occupancy image reused across frames.
    cv::Mat resized_image_;
    // Counter used when saving occupancy images.
    std::size_t image_counter_;
    // Contours after approximation and filtering.
    std::vector<std::vector<cv::Point2f>> refined_contours_;
    // OpenCV hierarchy of the raw contours.
    std::vector<cv::Vec4i> refined_hierarchy_;
    // Current odometry vertex.
    NavigationNode::SharedPtr odometry_node_;

    // Occupancy image side length.
    int image_size_;
    // Occupancy image center index.
    int image_center_;
    // Resized image side length.
    int resized_image_size_;
    // Resized image center index.
    int resized_image_center_;
    // Minimum vertex spacing after approximation.
    float distance_limit_;
    // Squared minimum vertex spacing.
    float distance_limit_squared_;
    // Cosine of half the alignment tolerance.
    float align_angle_cosine_;
    // Squared cosine of half the alignment tolerance.
    float align_angle_cosine_squared_;
    // Reciprocal of the voxel size.
    float inverse_voxel_size_;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_CONTOUR_CONTOUR_DETECTOR_HPP_
