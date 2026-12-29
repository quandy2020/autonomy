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
 * @file cloud_convert.hpp
 * @brief Convert Point3D / PCL clouds to and from automsgs Point and PointCloud2.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_CLOUD_CONVERT_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_CLOUD_CONVERT_HPP_

#include <string>

#include <automsgs/msgs/geometry_msgs/point.pb.h>
#include <automsgs/msgs/sensor_msgs/point_cloud2.pb.h>

#include "autonomy/planning/planner/far_planner/common/point.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::CloudConvert
 * @brief Convert Point3D / PCL clouds to and from automsgs Point and PointCloud2.
 */
class CloudConvert {
public:
    CloudConvert() = delete;

    /**
     * @brief Convert Point3D to geometry_msgs/Point.
     * @param[in] point Input point; intensity is not written.
     * @return Point containing only x/y/z.
     */
    static automsgs::msgs::geometry_msgs::Point ToGeometryPoint(const Point3D& point) {
        automsgs::msgs::geometry_msgs::Point output_point;
        output_point.set_x(point.x());
        output_point.set_y(point.y());
        output_point.set_z(point.z());
        return output_point;
    }

    /**
     * @brief Convert geometry_msgs/Point to Point3D.
     * @param[in] point Input message.
     * @return Point3D with xyz cast to float and intensity 0.
     */
    static Point3D FromGeometryPoint(const automsgs::msgs::geometry_msgs::Point& point) {
        return Point3D(static_cast<float>(point.x()),
                       static_cast<float>(point.y()),
                       static_cast<float>(point.z()));
    }

    /**
     * @brief Decode PointCloud2 into a PCL PointXYZI cloud.
     * @param[in] message Input cloud; must contain FLOAT32 x/y/z.
     * @param[out] cloud Output cloud; may be null.
     * @return false if fields, stride, or buffer are invalid; on success, drops non-finite xyz.
     */
    static bool CloudFromMessage(const automsgs::msgs::sensor_msgs::PointCloud2& message,
                             const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud,
                             bool* has_intensity = nullptr);

    /**
     * @brief Read the PointCloud2 frame_id.
     * @param[in] message Input cloud.
     * @return Reference to message.header().frame_id(); lifetime matches message.
     */
    static const std::string& CloudFrameId(
        const automsgs::msgs::sensor_msgs::PointCloud2& message) {
        return message.header().frame_id();
    }

    /**
     * @brief Encode a PCL PointXYZI cloud as packed PointCloud2.
     * @param[in] cloud Input cloud.
     * @param[out] message Output message; returns immediately if null.
     * @param[in] frame_id Written to header.frame_id.
     */
    static void CloudToMessage(const pcl::PointCloud<pcl::PointXYZI>& cloud,
                           automsgs::msgs::sensor_msgs::PointCloud2* message,
                           const std::string& frame_id);

    /**
     * @brief Current system time in seconds.
     * @return Seconds since the Unix epoch, used as the cloud intensity timestamp.
     */
    static double NowSeconds();
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_CLOUD_CONVERT_HPP_
