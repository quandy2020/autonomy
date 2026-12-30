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
 * @file cloud_operations.cpp
 * @brief PCL cloud filtering, stacking, conversion, and frame transforms (implementation).
 */

#include "autonomy/planning/planner/far_planner/common/cloud_operations.hpp"

#include <cmath>
#include <vector>

#include <Eigen/Geometry>
#include <pcl/common/io.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/voxel_grid.h>

#include "autonomy/common/logging.hpp"
#include "autonomy/planning/planner/far_planner/common/cloud_convert.hpp"
#include "autonomy/planning/planner/far_planner/common/node_query.hpp"
#include "autonomy/transform/tf2/exceptions.h"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
namespace {

void CompactFinite(pcl::PointCloud<pcl::PointXYZI>& cloud) {
    auto& points = cloud.points;
    std::size_t write = 0;
    for (std::size_t read = 0; read < points.size(); ++read) {
        const auto& point = points[read];
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
            continue;
        }
        points[write++] = point;
    }
    points.resize(write);
    cloud.width = static_cast<std::uint32_t>(write);
    cloud.height = 1;
}

float SquaredDistance(const pcl::PointXYZI& point, const Point3D& centroid) {
    const float delta_x = point.x - centroid.x();
    const float delta_y = point.y - centroid.y();
    const float delta_z = point.z - centroid.z();
    return delta_x * delta_x + delta_y * delta_y + delta_z * delta_z;
}

}  // namespace

void CloudOperations::FilterCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud, const Eigen::Vector3d& leaf_size) {
    if (!cloud || cloud->empty()) {
        return;
    }
    pcl::PointCloud<pcl::PointXYZI> filtered;
    pcl::VoxelGrid<pcl::PointXYZI> voxel;
    voxel.setInputCloud(cloud);
    voxel.setLeafSize(static_cast<float>(leaf_size.x()),
                      static_cast<float>(leaf_size.y()),
                      static_cast<float>(leaf_size.z()));
    voxel.filter(filtered);
    *cloud = std::move(filtered);
}

void CloudOperations::FilterCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud, float leaf_size) {
    CloudOperations::FilterCloud(cloud, Eigen::Vector3d(leaf_size, leaf_size, leaf_size));
}

void CloudOperations::RemoveNonFinitePoints(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud) {
    if (!cloud) {
        return;
    }
    CompactFinite(*cloud);
}

pcl::PointXYZI CloudOperations::ToPclPoint(const Point3D& point) {
    pcl::PointXYZI pcl_point;
    pcl_point.x = point.x();
    pcl_point.y = point.y();
    pcl_point.z = point.z();
    pcl_point.intensity = point.intensity();
    return pcl_point;
}

void CloudOperations::ExtractNewObstaclePointCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& input_cloud,
                                              const pcl::PointCloud<pcl::PointXYZI>::Ptr& reference_cloud,
                                              const pcl::PointCloud<pcl::PointXYZI>::Ptr& new_cloud) {
    pcl::PointCloud<pcl::PointXYZI>::Ptr merged(new pcl::PointCloud<pcl::PointXYZI>());
    CloudOperations::ResetCloudIntensity(input_cloud, false);
    CloudOperations::ResetCloudIntensity(reference_cloud, true);
    new_cloud->clear();
    *merged = *input_cloud + *reference_cloud;
    CloudOperations::FilterCloud(merged, PlannerContext::Active().leaf_size * 2.0f);
    new_cloud->points.reserve(merged->size());
    for (const auto& point : merged->points) {
        if (point.intensity < PlannerContext::Active().new_point_intensity_threshold) {
            new_cloud->points.push_back(point);
        }
    }
    new_cloud->width = static_cast<std::uint32_t>(new_cloud->points.size());
    new_cloud->height = 1;
}

void CloudOperations::ResetCloudIntensity(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud, bool is_high_intensity) {
    const float value = is_high_intensity ? 255.0f : 0.0f;
    for (auto& point : cloud->points) {
        point.intensity = value;
    }
}

void CloudOperations::ResetCloudIntensityWithTime(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud) {
    const float elapsed_seconds = static_cast<float>(CloudConvert::NowSeconds() - PlannerContext::Active().system_start_time);
    for (auto& point : cloud->points) {
        point.intensity = elapsed_seconds;
    }
}

void CloudOperations::CropPointCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& input_cloud,
                                   const pcl::PointCloud<pcl::PointXYZI>::Ptr& cropped_cloud,
                                   const Point3D& centroid,
                                   float range) {
    const float range_squared = range * range;
    cropped_cloud->clear();
    cropped_cloud->points.reserve(input_cloud->size());
    for (const auto& point : input_cloud->points) {
        if (SquaredDistance(point, centroid) < range_squared) {
            cropped_cloud->points.push_back(point);
        }
    }
    cropped_cloud->width = static_cast<std::uint32_t>(cropped_cloud->points.size());
    cropped_cloud->height = 1;
}

void CloudOperations::CropPointCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud,
                                   const Point3D& centroid,
                                   float range) {
    const float range_squared = range * range;
    auto& points = cloud->points;
    std::size_t write = 0;
    for (std::size_t read = 0; read < points.size(); ++read) {
        if (SquaredDistance(points[read], centroid) < range_squared) {
            points[write++] = points[read];
        }
    }
    points.resize(write);
    cloud->width = static_cast<std::uint32_t>(write);
    cloud->height = 1;
}

void CloudOperations::CropCloudWithinHeight(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud, float height) {
    auto& points = cloud->points;
    std::size_t write = 0;
    for (std::size_t read = 0; read < points.size(); ++read) {
        if (!NodeQuery::IsPointInToleratedHeight(points[read], height)) {
            continue;
        }
        points[write++] = points[read];
    }
    points.resize(write);
    cloud->width = static_cast<std::uint32_t>(write);
    cloud->height = 1;
}

void CloudOperations::CropBoxCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud,
                                   const Point3D& center,
                                   const Point3D& crop_size) {
    pcl::CropBox<pcl::PointXYZI> box;
    pcl::PointCloud<pcl::PointXYZI> cropped;
    box.setMin(Eigen::Vector4f(center.x() - crop_size.x(),
                               center.y() - crop_size.y(),
                               center.z() - crop_size.z(), 1.0f));
    box.setMax(Eigen::Vector4f(center.x() + crop_size.x(),
                               center.y() + crop_size.y(),
                               center.z() + crop_size.z(), 1.0f));
    box.setInputCloud(cloud);
    box.filter(cropped);
    *cloud = std::move(cropped);
}

void CloudOperations::ClusterFilterCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud,
                                         float radius,
                                         std::size_t count_threshold) {
    if (!cloud || cloud->empty()) {
        return;
    }
    PlannerContext::Active().filter_cloud_kd_tree_->setInputCloud(cloud);
    auto& points = cloud->points;
    std::size_t write = 0;
    for (std::size_t read = 0; read < points.size(); ++read) {
        const Point3D query(points[read]);
        if (CloudOperations::CountTreeNeighbors(query, radius, PlannerContext::Active().filter_cloud_kd_tree_) > count_threshold) {
            points[write++] = points[read];
        }
    }
    points.resize(write);
    cloud->width = static_cast<std::uint32_t>(write);
    cloud->height = 1;
}

void CloudOperations::TransferCloud(const Point3D& translation, const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud) {
    for (auto& point : cloud->points) {
        point.x += translation.x();
        point.y += translation.y();
        point.z += translation.z();
    }
}

void CloudOperations::ConvertCloudToPointCloud(const std::vector<Point3D>& point_stack,
                                        const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud) {
    cloud->clear();
    cloud->points.reserve(point_stack.size());
    for (const auto& point : point_stack) {
        if (!std::isfinite(point.x()) || !std::isfinite(point.y()) || !std::isfinite(point.z())) {
            continue;
        }
        cloud->points.push_back(CloudOperations::ToPclPoint(point));
    }
    cloud->width = static_cast<std::uint32_t>(cloud->points.size());
    cloud->height = 1;
}

void CloudOperations::ConvertContourNodeStackToPointCloud(const std::vector<ContourNode::SharedPtr>& contour_nodes,
                                              const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud) {
    cloud->clear();
    cloud->points.resize(contour_nodes.size());
    for (std::size_t i = 0; i < contour_nodes.size(); ++i) {
        cloud->points[i] = CloudOperations::ToPclPoint(contour_nodes[i]->position);
    }
    cloud->width = static_cast<std::uint32_t>(contour_nodes.size());
    cloud->height = 1;
}

void CloudOperations::TransformPointCloudFrame(
    const std::string& from_frame_id,
    const std::string& to_frame_id,
    const std::shared_ptr<autonomy::transform::Buffer>& transform_buffer,
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud) {
    if (!cloud || cloud->empty() || !transform_buffer) {
        return;
    }
    automsgs::msgs::builtin_interfaces::Time stamp;
    const auto transform = transform_buffer->lookupTransform(to_frame_id, from_frame_id, stamp);
    const auto& rotation_message = transform.transform().rotation();
    const auto& translation_message = transform.transform().translation();
    const Eigen::Quaternionf rotation(static_cast<float>(rotation_message.w()),
                                      static_cast<float>(rotation_message.x()),
                                      static_cast<float>(rotation_message.y()),
                                      static_cast<float>(rotation_message.z()));
    const Eigen::Vector3f translation(static_cast<float>(translation_message.x()),
                                      static_cast<float>(translation_message.y()),
                                      static_cast<float>(translation_message.z()));
    for (auto& point : cloud->points) {
        const Eigen::Vector3f transformed =
            rotation * Eigen::Vector3f(point.x, point.y, point.z) + translation;
        point.x = transformed.x();
        point.y = transformed.y();
        point.z = transformed.z();
    }
}

void CloudOperations::TransformPointFrame(
    const std::string& from_frame_id,
    const std::string& to_frame_id,
    const std::shared_ptr<autonomy::transform::Buffer>& transform_buffer,
    Point3D& point) {
    if (!transform_buffer) {
        return;
    }
    try {
        automsgs::msgs::builtin_interfaces::Time stamp;
        const auto transform = transform_buffer->lookupTransform(to_frame_id, from_frame_id, stamp);
        const auto& rotation_message = transform.transform().rotation();
        const auto& translation_message = transform.transform().translation();
        const Eigen::Quaternionf rotation(static_cast<float>(rotation_message.w()),
                                          static_cast<float>(rotation_message.x()),
                                          static_cast<float>(rotation_message.y()),
                                          static_cast<float>(rotation_message.z()));
        const Eigen::Vector3f transformed =
            rotation * Eigen::Vector3f(point.x(), point.y(), point.z()) +
            Eigen::Vector3f(static_cast<float>(translation_message.x()),
                            static_cast<float>(translation_message.y()),
                            static_cast<float>(translation_message.z()));
        point.set_x(transformed.x());
        point.set_y(transformed.y());
        point.set_z(transformed.z());
    } catch (const autonomy::transform::tf2::TransformException& exception) {
        AERROR << "CloudOperations: Point3D TF lookup failed: " << exception.what();
    }
}

bool CloudOperations::IsSameFrameId(const std::string& current_frame,
                                    const std::string& reference_frame) {
    if (current_frame.empty() || reference_frame.empty()) {
        return true;
    }
    const std::string current =
        current_frame[0] == '/' ? current_frame.substr(1) : current_frame;
    const std::string reference =
        reference_frame[0] == '/' ? reference_frame.substr(1) : reference_frame;
    return current == reference;
}

void CloudOperations::ExtractFreeAndObstacleCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& input_cloud,
                                             const pcl::PointCloud<pcl::PointXYZI>::Ptr& free_cloud,
                                             const pcl::PointCloud<pcl::PointXYZI>::Ptr& obstacle_cloud) {
    free_cloud->clear();
    obstacle_cloud->clear();
    free_cloud->points.reserve(input_cloud->size());
    obstacle_cloud->points.reserve(input_cloud->size());
    for (const auto& point : input_cloud->points) {
        if (point.intensity < PlannerContext::Active().free_space_intensity) {
            free_cloud->points.push_back(point);
        } else {
            obstacle_cloud->points.push_back(point);
        }
    }
    free_cloud->width = static_cast<std::uint32_t>(free_cloud->points.size());
    free_cloud->height = 1;
    obstacle_cloud->width = static_cast<std::uint32_t>(obstacle_cloud->points.size());
    obstacle_cloud->height = 1;
}

void CloudOperations::UpdateKdTrees(const pcl::PointCloud<pcl::PointXYZI>::Ptr& new_obstacle_cloud) {
    if (!new_obstacle_cloud->empty()) {
        PlannerContext::Active().new_cloud_kd_tree_->setInputCloud(new_obstacle_cloud);
    } else {
        CloudOperations::ClearKdTree(new_obstacle_cloud, PlannerContext::Active().new_cloud_kd_tree_);
    }
}

void CloudOperations::ClearKdTree(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud, const pcl::KdTreeFLANN<pcl::PointXYZI>::Ptr& tree) {
    pcl::PointXYZI origin;
    origin.x = origin.y = origin.z = 0.0f;
    cloud->resize(1);
    cloud->points[0] = origin;
    tree->setInputCloud(cloud);
}

bool CloudOperations::IsPointNearNewPoints(const Point3D& point, bool is_creation) {
    const int neighbor_count = static_cast<int>(CloudOperations::CountNewObstacleNeighbors(point, PlannerContext::Active().match_distance));
    const int threshold = is_creation ? static_cast<int>(std::round(PlannerContext::Active().new_point_count / 2.0f))
                                      : PlannerContext::Active().new_point_count;
    return neighbor_count > threshold;
}

std::size_t CloudOperations::CountTreeNeighbors(const Point3D& point,
                                             float radius,
                                             const pcl::KdTreeFLANN<pcl::PointXYZI>::Ptr& tree) {
    if (!std::isfinite(point.x()) || !std::isfinite(point.y()) || !std::isfinite(point.z()) ||
        !tree || !tree->getInputCloud() || tree->getInputCloud()->empty()) {
        return 0;
    }
    thread_local std::vector<int> indices;
    thread_local std::vector<float> squared_distances;
    pcl::PointXYZI query;
    query.x = point.x();
    query.y = point.y();
    query.z = point.z();
    tree->radiusSearch(query, radius, indices, squared_distances);
    return indices.size();
}

std::size_t CloudOperations::CountNewObstacleNeighbors(const Point3D& point, float radius) {
    return CloudOperations::CountTreeNeighbors(point, radius, PlannerContext::Active().new_cloud_kd_tree_);
}

void CloudOperations::FlattenPointCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& input_cloud,
                                       const pcl::PointCloud<pcl::PointXYZI>::Ptr& flattened_cloud,
                                       bool is_downsample) {
    pcl::copyPointCloud(*input_cloud, *flattened_cloud);
    for (auto& point : flattened_cloud->points) {
        point.z = 0.0f;
    }
    if (is_downsample) {
        CloudOperations::FilterCloud(flattened_cloud, PlannerContext::Active().leaf_size);
    }
}

void CloudOperations::InflateCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& obstacle_cloud,
                                   float resolution,
                                   int inflate_size,
                                   bool inflate_vertical) {
    const std::size_t current_size = obstacle_cloud->size();
    const int vertical_size = inflate_vertical ? inflate_size + 1 : inflate_size;
    const int span = inflate_size * 2 + 1;
    const int vertical_span = vertical_size * 2 + 1;
    obstacle_cloud->points.reserve(current_size * static_cast<std::size_t>(span * span * vertical_span + 1));
    for (std::size_t index = 0; index < current_size; ++index) {
        const pcl::PointXYZI source = obstacle_cloud->points[index];
        for (int offset_x = -inflate_size; offset_x <= inflate_size; ++offset_x) {
            for (int offset_y = -inflate_size; offset_y <= inflate_size; ++offset_y) {
                for (int offset_z = -vertical_size; offset_z <= vertical_size; ++offset_z) {
                    pcl::PointXYZI inflated = source;
                    inflated.x = source.x + static_cast<float>(offset_x) * resolution;
                    inflated.y = source.y + static_cast<float>(offset_y) * resolution;
                    inflated.z = source.z + static_cast<float>(offset_z) * resolution;
                    obstacle_cloud->points.push_back(inflated);
                }
            }
        }
    }
    obstacle_cloud->width = static_cast<std::uint32_t>(obstacle_cloud->points.size());
    obstacle_cloud->height = 1;
    CloudOperations::FilterCloud(obstacle_cloud, resolution);
}

void CloudOperations::ExtractOverlapCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& input_cloud,
                                          const pcl::PointCloud<pcl::PointXYZI>::Ptr& reference_cloud,
                                          const pcl::PointCloud<pcl::PointXYZI>::Ptr& overlap_cloud,
                                          float margin_ratio) {
    pcl::PointCloud<pcl::PointXYZI>::Ptr merged(new pcl::PointCloud<pcl::PointXYZI>());
    CloudOperations::ResetCloudIntensity(input_cloud, true);
    CloudOperations::ResetCloudIntensity(reference_cloud, false);
    *merged = *input_cloud + *reference_cloud;
    CloudOperations::FilterCloud(merged, margin_ratio * PlannerContext::Active().leaf_size);
    overlap_cloud->clear();
    overlap_cloud->points.reserve(merged->size());
    for (const auto& point : merged->points) {
        if (point.intensity > 0.0f && point.intensity < 255.0f) {
            overlap_cloud->points.push_back(point);
        }
    }
    overlap_cloud->width = static_cast<std::uint32_t>(overlap_cloud->points.size());
    overlap_cloud->height = 1;
}

void CloudOperations::RemoveOverlapCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud,
                                         const pcl::PointCloud<pcl::PointXYZI>::Ptr& reference_cloud,
                                         bool copy_reference) {
    if (reference_cloud->empty() || cloud->empty()) {
        return;
    }
    pcl::PointCloud<pcl::PointXYZI>::Ptr merged(new pcl::PointCloud<pcl::PointXYZI>());
    pcl::PointCloud<pcl::PointXYZI>::Ptr working_reference = reference_cloud;
    if (copy_reference) {
        working_reference.reset(new pcl::PointCloud<pcl::PointXYZI>());
        pcl::copyPointCloud(*reference_cloud, *working_reference);
    }
    CloudOperations::ResetCloudIntensity(cloud, true);
    CloudOperations::ResetCloudIntensity(working_reference, false);
    *merged = *cloud + *working_reference;
    CloudOperations::FilterCloud(merged, PlannerContext::Active().leaf_size * 1.2f);
    cloud->clear();
    cloud->points.reserve(merged->size());
    for (const auto& point : merged->points) {
        if (point.intensity >= 255.0f) {
            cloud->points.push_back(point);
        }
    }
    cloud->width = static_cast<std::uint32_t>(cloud->points.size());
    cloud->height = 1;
}

void CloudOperations::StackCloudByTime(const pcl::PointCloud<pcl::PointXYZI>::Ptr& current_cloud,
                                       const pcl::PointCloud<pcl::PointXYZI>::Ptr& stacked_cloud,
                                       float duration) {
    pcl::PointIndices::Ptr outliers(new pcl::PointIndices());
    CloudOperations::ResetCloudIntensityWithTime(current_cloud);
    *stacked_cloud += *current_cloud;
    const float elapsed_seconds = static_cast<float>(CloudConvert::NowSeconds() - PlannerContext::Active().system_start_time);
    outliers->indices.reserve(stacked_cloud->size());
    for (std::size_t i = 0; i < stacked_cloud->size(); ++i) {
        if (elapsed_seconds - stacked_cloud->points[i].intensity > duration) {
            outliers->indices.push_back(static_cast<int>(i));
        }
    }
    CloudOperations::RemoveIndicesFromCloud(outliers, stacked_cloud);
}

void CloudOperations::RemoveIndicesFromCloud(const pcl::PointIndices::Ptr& outliers,
                                             const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud) {
    pcl::ExtractIndices<pcl::PointXYZI> extract;
    extract.setInputCloud(cloud);
    extract.setIndices(outliers);
    extract.setNegative(true);
    extract.filter(*cloud);
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
