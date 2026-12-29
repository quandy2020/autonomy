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
 * @file contour_detector.cpp
 * @brief Terrain occupancy image and contour extraction for FAR (implementation).
 */

#include "autonomy/planning/planner/far_planner/contour/contour_detector.hpp"

#include <cmath>
#include <string>
#include <utility>

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include "autonomy/common/logging.hpp"
#include "autonomy/common/math/math.hpp"
#include "autonomy/planning/planner/far_planner/common/geometry.hpp"
#include "autonomy/planning/planner/far_planner/common/planner_context.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
namespace {

float PixelDistanceSquared(const cv::Point2f& first, const cv::Point2f& second) {
    const float delta_x = first.x - second.x;
    const float delta_y = first.y - second.y;
    return delta_x * delta_x + delta_y * delta_y;
}

void CompactContours(std::vector<std::vector<cv::Point2f>>& contours,
                     const std::unordered_set<int>& remove_indices) {
    if (remove_indices.empty()) {
        return;
    }
    std::size_t write_index = 0;
    for (std::size_t i = 0; i < contours.size(); ++i) {
        if (remove_indices.find(static_cast<int>(i)) != remove_indices.end()) {
            continue;
        }
        if (write_index != i) {
            contours[write_index] = std::move(contours[i]);
        }
        ++write_index;
    }
    contours.resize(write_index);
}

}  // namespace

void ContourDetector::Initialize(const ContourDetectParams& params) {
    detect_params_ = params;
    image_size_ = static_cast<int>(
        std::ceil(detect_params_.sensor_range * 2.0f / detect_params_.voxel_dimension));
    if (image_size_ % 2 == 0) {
        image_size_++;
    }
    resized_image_size_ =
        image_size_ * static_cast<int>(detect_params_.resize_ratio);
    image_center_ = image_size_ / 2;
    resized_image_center_ = resized_image_size_ / 2;
    image_matrix_ = cv::Mat::zeros(image_size_, image_size_, CV_32FC1);
    resized_image_.release();
    image_counter_ = 0;
    odometry_node_ = nullptr;
    refined_contours_.clear();
    refined_hierarchy_.clear();
    constexpr float kDistanceLimitScale = 1.5f;
    distance_limit_ = detect_params_.resize_ratio * kDistanceLimitScale;
    distance_limit_squared_ = distance_limit_ * distance_limit_;
    align_angle_cosine_ =
        std::cos(PlannerContext::Active().accept_alignment / 2.0f);
    align_angle_cosine_squared_ = align_angle_cosine_ * align_angle_cosine_;
    inverse_voxel_size_ = 1.0f / detect_params_.voxel_dimension;
}

void ContourDetector::BuildTerrainImageAndExtractContour(
    const NavigationNode::SharedPtr& odometry_node,
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& surround_cloud,
    std::vector<std::vector<Point3D>>& real_world_contour) {
    UpdateOdometry(odometry_node);
    ResetImage(image_matrix_);
    UpdateImageWithCloud(surround_cloud, image_matrix_);
    ExtractContourFromImage(image_matrix_, refined_contours_, real_world_contour);
}

void ContourDetector::UpdateImageWithCloud(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud, cv::Mat& image) {
    int row_index = 0;
    int column_index = 0;
    const int max_index = image_size_ - 1;
    for (const auto& pcl_point : cloud->points) {
        PointToImageIndex(pcl_point, odometry_position_, row_index, column_index,
                              false, false);
        if (!IsImageIndexValid(row_index, column_index)) {
            continue;
        }
        if (row_index > 0 && row_index < max_index && column_index > 0 &&
            column_index < max_index) {
            for (int row_offset = -1; row_offset <= 1; ++row_offset) {
                float* row = image.ptr<float>(row_index + row_offset);
                row[column_index - 1] += 1.0f;
                row[column_index] += 1.0f;
                row[column_index + 1] += 1.0f;
            }
            continue;
        }
        for (int row_offset = -1; row_offset <= 1; ++row_offset) {
            const int inflated_row = row_index + row_offset;
            if (inflated_row < 0 || inflated_row > max_index) {
                continue;
            }
            float* row = image.ptr<float>(inflated_row);
            for (int column_offset = -1; column_offset <= 1; ++column_offset) {
                const int inflated_column = column_index + column_offset;
                if (inflated_column >= 0 && inflated_column <= max_index) {
                    row[inflated_column] += 1.0f;
                }
            }
        }
    }
    if (!PlannerContext::Active().is_static_environment) {
        cv::threshold(image, image, detect_params_.threshold_value, 1.0,
                      cv::ThresholdTypes::THRESH_BINARY);
    }
    if (detect_params_.is_save_image) {
        SaveCurrentImage(image);
    }
}

void ContourDetector::ResizeAndBlurImage(const cv::Mat& image, cv::Mat& resized_image) {
    image.convertTo(resized_image, CV_8UC1, 255);
    cv::resize(resized_image, resized_image, cv::Size(), detect_params_.resize_ratio,
               detect_params_.resize_ratio, cv::InterpolationFlags::INTER_LINEAR);
    cv::boxFilter(resized_image, resized_image, -1,
                  cv::Size(detect_params_.blur_size, detect_params_.blur_size),
                  cv::Point2i(-1, -1), false);
}

void ContourDetector::ExtractContourFromImage(
    const cv::Mat& image,
    std::vector<std::vector<cv::Point2f>>& image_contours,
    std::vector<std::vector<Point3D>>& real_world_contour) {
    ResizeAndBlurImage(image, resized_image_);
    ExtractRefinedContours(resized_image_, image_contours);
    ConvertContoursToRealWorld(image_contours, real_world_contour);
}

void ContourDetector::ConvertContoursToRealWorld(
    const std::vector<std::vector<cv::Point2f>>& image_contours,
    std::vector<std::vector<Point3D>>& real_world_contours) {
    const std::size_t contour_count = image_contours.size();
    real_world_contours.clear();
    real_world_contours.resize(contour_count);
    for (std::size_t i = 0; i < contour_count; i++) {
        ConvertOpenCvToPoint3D(image_contours[i], real_world_contours[i], true);
    }
}

void ContourDetector::ShowCornerImage(
    const cv::Mat& image, const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud) {
    (void)image;
    cv::Mat destination =
        cv::Mat::zeros(resized_image_size_, resized_image_size_, CV_8UC3);
    constexpr float kCircleScale = 1.5f;
    const int circle_size =
        static_cast<int>(detect_params_.resize_ratio * kCircleScale);
    for (std::size_t i = 0; i < cloud->size(); i++) {
        const cv::Point2f opencv_point =
            ConvertPoint3DToOpenCv(cloud->points[i], odometry_position_, true);
        cv::circle(destination, opencv_point, circle_size, cv::Scalar(128, 128, 128),
                   -1);
    }
    cv::circle(destination, free_odometry_resized_, circle_size, cv::Scalar(0, 0, 255),
               -1);
    std::vector<std::vector<cv::Point2i>> round_contours;
    RoundContours(refined_contours_, round_contours);
    for (std::size_t index = 0; index < round_contours.size(); index++) {
        const cv::Scalar color(rand() & 255, rand() & 255, rand() & 255);
        cv::drawContours(destination, round_contours, static_cast<int>(index), color,
                         cv::LineTypes::LINE_4);
    }
    cv::imshow("Obstacle Cloud Image", destination);
    cv::waitKey(30);
}

void ContourDetector::ExtractRefinedContours(
    const cv::Mat& image, std::vector<std::vector<cv::Point2f>>& refined_contours) {
    std::vector<std::vector<cv::Point2i>> raw_contours;
    refined_contours.clear();
    refined_hierarchy_.clear();
    cv::findContours(image, raw_contours, refined_hierarchy_,
                     cv::RetrievalModes::RETR_TREE,
                     cv::ContourApproximationModes::CHAIN_APPROX_TC89_L1);

    refined_contours.resize(raw_contours.size());
    for (std::size_t i = 0; i < raw_contours.size(); i++) {
        cv::approxPolyDP(raw_contours[i], refined_contours[i], distance_limit_, true);
    }
    TopologyFilterContours(refined_contours);
    AdjacentDistanceFilter(refined_contours);
}

void ContourDetector::AdjacentDistanceFilter(
    std::vector<std::vector<cv::Point2f>>& contours) {
    std::unordered_set<int> remove_indices;
    for (std::size_t i = 0; i < contours.size(); i++) {
        auto& contour = contours[i];
        const std::size_t contour_size = contour.size();
        std::size_t refined_index = 0;
        for (std::size_t j = 0; j < contour_size; j++) {
            const cv::Point2f point = contour[j];
            if (refined_index < 1 ||
                PixelDistanceSquared(contour[refined_index - 1], point) >
                    distance_limit_squared_) {
                RemoveWallConnection(contour, point, refined_index);
                contour[refined_index] = point;
                refined_index++;
            }
        }
        if (refined_index == 0) {
            remove_indices.insert(static_cast<int>(i));
            continue;
        }
        RemoveWallConnection(contour, contour[0], refined_index);
        contour.resize(refined_index);
        if (refined_index > 1 &&
            PixelDistanceSquared(contour.front(), contour.back()) <
                distance_limit_squared_) {
            contour.pop_back();
        }
        if (contour.size() < 3) {
            remove_indices.insert(static_cast<int>(i));
        }
    }
    CompactContours(contours, remove_indices);
}

void ContourDetector::TopologyFilterContours(
    std::vector<std::vector<cv::Point2f>>& contours) {
    std::unordered_set<int> remove_indices;
    for (std::size_t i = 0; i < contours.size(); i++) {
        if (remove_indices.find(static_cast<int>(i)) != remove_indices.end()) {
            continue;
        }
        const auto& polygon = contours[i];
        if (polygon.size() < 3) {
            remove_indices.insert(static_cast<int>(i));
        } else if (!Geometry::PointInsidePolygon(polygon, free_odometry_resized_)) {
            InternalContourIndices(refined_hierarchy_, i, remove_indices);
        }
    }
    CompactContours(contours, remove_indices);
}

void ContourDetector::UpdateOdometry(const NavigationNode::SharedPtr& odometry_node) {
    odometry_position_ = odometry_node->position;
    odometry_node_ = odometry_node;
    free_odometry_resized_ = ConvertPoint3DToOpenCv(
        PlannerContext::Active().free_odometry_position, odometry_position_, true);
}

void ContourDetector::ConvertOpenCvToPoint3D(
    const std::vector<cv::Point2f>& opencv_points, std::vector<Point3D>& points,
    bool is_resized_image) {
    const std::size_t point_count = opencv_points.size();
    points.clear();
    points.resize(point_count);
    for (std::size_t i = 0; i < point_count; i++) {
        points[i] = ConvertOpenCvPointToPoint3D(opencv_points[i], odometry_position_,
                                                is_resized_image);
    }
}

void ContourDetector::RemoveWallConnection(const std::vector<cv::Point2f>& contour,
                                           const cv::Point2f& added_point,
                                           std::size_t& refined_index) {
    while (refined_index >= 2 &&
           IsPreviousWallVertex(contour[refined_index - 2],
                                contour[refined_index - 1], added_point)) {
        --refined_index;
    }
}

void ContourDetector::InternalContourIndices(
    const std::vector<cv::Vec4i>& hierarchy, std::size_t high_index,
    std::unordered_set<int>& internal_indices) {
    if (hierarchy[high_index][2] == -1) {
        return;
    }
    SameAndLowerLevelIndices(hierarchy, hierarchy[high_index][2], internal_indices);
}

void ContourDetector::SameAndLowerLevelIndices(
    const std::vector<cv::Vec4i>& hierarchy, std::size_t current_index,
    std::unordered_set<int>& remove_indices) {
    if (static_cast<int>(current_index) == -1) {
        return;
    }
    int next_index = static_cast<int>(current_index);
    while (next_index != -1) {
        remove_indices.insert(next_index);
        SameAndLowerLevelIndices(hierarchy, hierarchy[next_index][2], remove_indices);
        next_index = hierarchy[next_index][0];
    }
}

void ContourDetector::ClampImageIndices(int& row_index, int& column_index,
                                  bool is_resized_image) {
    const int max_size = is_resized_image ? resized_image_size_ : image_size_;
    row_index = autonomy::common::math::Clamp(row_index, 0, max_size - 1);
    column_index = autonomy::common::math::Clamp(column_index, 0, max_size - 1);
}

bool ContourDetector::IsImageIndexValid(int row_index, int column_index,
                                     bool is_resized_image) {
    const int max_size = is_resized_image ? resized_image_size_ : image_size_;
    return row_index >= 0 && row_index < max_size && column_index >= 0 &&
           column_index < max_size;
}

void ContourDetector::ResetImage(cv::Mat& image) {
    if (image.rows != image_size_ || image.cols != image_size_ ||
        image.type() != CV_32FC1) {
        image = cv::Mat::zeros(image_size_, image_size_, CV_32FC1);
        return;
    }
    image.setTo(0);
}

Point3D ContourDetector::ConvertOpenCvPointToPoint3D(const cv::Point2f& opencv_point,
                                                     const Point3D& center_position,
                                                     bool is_resized_image) {
    Point3D point;
    const int center_index =
        is_resized_image ? resized_image_center_ : image_center_;
    const float ratio = is_resized_image ? detect_params_.resize_ratio : 1.0f;
    point.set_x((opencv_point.y - center_index) * detect_params_.voxel_dimension /
                    ratio +
                center_position.x());
    point.set_y((opencv_point.x - center_index) * detect_params_.voxel_dimension /
                    ratio +
                center_position.y());
    point.set_z(odometry_position_.z());
    return point;
}

void ContourDetector::SaveCurrentImage(const cv::Mat& image) {
    if (image.empty()) {
        return;
    }
    cv::Mat saved_image;
    image.convertTo(saved_image, CV_8UC1, 255);
    const std::string filename = std::to_string(image_counter_);
    const std::string image_name = detect_params_.image_path + filename + ".tiff";
    cv::imwrite(image_name, saved_image);
    if (PlannerContext::Active().is_debug) {
        AWARN << "CD: image save success!";
    }
    image_counter_++;
}

bool ContourDetector::IsPreviousWallVertex(const cv::Point2f& first_point,
                                           const cv::Point2f& middle_point,
                                           const cv::Point2f& added_point) {
    const float first_x = first_point.x - middle_point.x;
    const float first_y = first_point.y - middle_point.y;
    const float second_x = added_point.x - middle_point.x;
    const float second_y = added_point.y - middle_point.y;
    const float first_norm_squared = first_x * first_x + first_y * first_y;
    const float second_norm_squared = second_x * second_x + second_y * second_y;
    if (first_norm_squared <= Point3D::kEpsilon ||
        second_norm_squared <= Point3D::kEpsilon) {
        return false;
    }
    const float dot = first_x * second_x + first_y * second_y;
    if (align_angle_cosine_ <= 0.f) {
        return true;
    }
    return dot * dot > align_angle_cosine_squared_ * first_norm_squared *
                           second_norm_squared;
}

void ContourDetector::RoundContours(
    const std::vector<std::vector<cv::Point2f>>& filtered_contours,
    std::vector<std::vector<cv::Point2i>>& round_contours) {
    const std::size_t contour_count = filtered_contours.size();
    round_contours.clear();
    round_contours.resize(contour_count);
    for (std::size_t i = 0; i < contour_count; i++) {
        const auto& contour = filtered_contours[i];
        round_contours[i].resize(contour.size());
        for (std::size_t j = 0; j < contour.size(); j++) {
            round_contours[i][j] = static_cast<cv::Point2i>(contour[j]);
        }
    }
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
