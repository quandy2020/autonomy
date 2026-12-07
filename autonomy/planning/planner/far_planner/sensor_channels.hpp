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
 * @file sensor_channels.hpp
 * @brief FAR observation-channel names aligned with autodriver/bridge.
 *
 * autodriver Lidar3dModule publishes `/{id}/points` (kLidar3d). RGB-D
 * PointCloudModule uses the same PointCloud2 modality under `camera/`.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_SENSOR_CHANNELS_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_SENSOR_CHANNELS_HPP_

#include <string>
#include <string_view>

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @brief Default 3D lidar PointCloud2 channel (autodriver Lidar3d `/points`).
 */
inline constexpr std::string_view kDefaultLidarPointsChannel = "/lidar/points";

/**
 * @brief Default RGB-D PointCloud2 channel (autodriver PointCloudModule).
 */
inline constexpr std::string_view kDefaultRgbdPointsChannel =
    "/camera/depth/points";

/**
 * @brief Derive a scan-cloud channel from a lidar points topic.
 *
 * Examples:
 * - /lidar/jt128/points → /lidar/jt128/scan
 * - /lidar/points       → /lidar/scan
 *
 * @param[in] points_channel Terrain / surround PointCloud2 channel.
 * @return Matching current-scan channel, or empty when @p points_channel is empty.
 */
inline std::string ScanChannelForPoints(const std::string& points_channel) {
    if (points_channel.empty()) {
        return {};
    }
    constexpr std::string_view kPoints = "/points";
    if (points_channel.size() >= kPoints.size() &&
        points_channel.compare(points_channel.size() - kPoints.size(),
                               kPoints.size(), kPoints) == 0) {
        return points_channel.substr(0, points_channel.size() - kPoints.size()) +
               "/scan";
    }
    return points_channel + "/scan";
}

/**
 * @brief Derive an RGB-D points channel from a depth image topic.
 *
 * Examples:
 * - /camera/depth/image_raw      → /camera/depth/points
 * - /camera/depth/image_rect_raw → /camera/depth/points
 *
 * @param[in] depth_image_channel Depth image channel from autodriver CameraModule.
 * @return Matching PointCloud2 channel, or empty when @p depth_image_channel is empty.
 */
inline std::string RgbdPointsChannelForDepthImage(
    const std::string& depth_image_channel) {
    if (depth_image_channel.empty()) {
        return {};
    }
    constexpr std::string_view kImageRectRaw = "/image_rect_raw";
    constexpr std::string_view kImageRaw = "/image_raw";
    if (depth_image_channel.size() >= kImageRectRaw.size() &&
        depth_image_channel.compare(depth_image_channel.size() - kImageRectRaw.size(),
                                    kImageRectRaw.size(), kImageRectRaw) == 0) {
        return depth_image_channel.substr(
                   0, depth_image_channel.size() - kImageRectRaw.size()) +
               "/points";
    }
    if (depth_image_channel.size() >= kImageRaw.size() &&
        depth_image_channel.compare(depth_image_channel.size() - kImageRaw.size(),
                                    kImageRaw.size(), kImageRaw) == 0) {
        return depth_image_channel.substr(
                   0, depth_image_channel.size() - kImageRaw.size()) +
               "/points";
    }
    return depth_image_channel + "/points";
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

/*
 * AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_SENSOR_CHANNELS_HPP_
 */
#endif
