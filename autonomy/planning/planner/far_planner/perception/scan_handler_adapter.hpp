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
 * @file scan_handler_adapter.hpp
 * @brief Autolink scan and terrain cloud ingress.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_SCAN_HANDLER_ADAPTER_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_SCAN_HANDLER_ADAPTER_HPP_

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <autolink/node/node.hpp>
#include <automsgs/msgs/geometry_msgs/point.pb.h>
#include <automsgs/msgs/sensor_msgs/point_cloud2.pb.h>

#include "autonomy/planning/planner/far_planner/common/point.hpp"
#include "autonomy/planning/planner/far_planner/perception/scan_handler_options.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::ScanHandlerAdapter
 * @brief Holds live scan and terrain clouds and subscribes to Autolink channels.
 *
 * Overlay points come from native Costmap conversion. Live clouds come from
 * Autolink readers. PendingScanCloud() merges both sources for Scheduler.
 */
class ScanHandlerAdapter {
public:
    /**
     * @brief Replace the overlay terrain or scan points.
     *
     * @param[in] points Overlay points in the world frame.
     * @param[in] current_scan True to store scan overlay points.
     */
    void FeedPoints(const std::vector<automsgs::msgs::geometry_msgs::Point>& points,
                    bool current_scan);

    /**
     * @brief Store a live scan or surrounding terrain cloud.
     *
     * @param[in] cloud Incoming cloud.
     * @param[in] current_scan True to store the current scan.
     * @param[in] frame_id Frame of @p cloud.
     */
    void FeedCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud, bool current_scan,
                   const std::string& frame_id = {});

    /**
     * @brief Store the local terrain cloud used in dynamic environments.
     *
     * @param[in] cloud Local terrain cloud.
     * @param[in] frame_id Frame of @p cloud.
     */
    void FeedLocalTerrain(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud,
                          const std::string& frame_id = {});

    /**
     * @brief Latest surrounding terrain cloud from Autolink.
     * @return Live terrain cloud, or null before the first sample.
     */
    pcl::PointCloud<pcl::PointXYZI>::Ptr SurroundTerrainCloud() const;

    /**
     * @brief Overlay terrain points converted to an intensity-coded cloud.
     * @return Overlay terrain cloud.
     */
    pcl::PointCloud<pcl::PointXYZI>::Ptr OverlayTerrainCloud() const;

    /**
     * @brief Overlay scan points merged with the live scan cloud.
     * @return Combined scan cloud.
     */
    pcl::PointCloud<pcl::PointXYZI>::Ptr PendingScanCloud() const;

    /**
     * @brief Latest local terrain cloud.
     * @return Local terrain cloud, or null before the first sample.
     */
    pcl::PointCloud<pcl::PointXYZI>::Ptr LocalTerrainCloud() const { return local_terrain_; }

    /**
     * @brief Frame of the live surrounding terrain cloud.
     * @return Frame id, empty before the first sample.
     */
    const std::string& SurroundTerrainFrame() const { return live_terrain_frame_; }

    /**
     * @brief Frame of the live scan cloud.
     * @return Frame id, empty before the first sample.
     */
    const std::string& ScanFrame() const { return live_scan_frame_; }

    /**
     * @brief Frame of the live local terrain cloud.
     * @return Frame id, empty before the first sample.
     */
    const std::string& LocalTerrainFrame() const { return local_terrain_frame_; }

    /**
     * @brief True if a non-empty surrounding terrain cloud is stored.
     * @return true when SurroundTerrainCloud() can be ingested.
     */
    bool HasSurroundTerrainCloud() const;

    /**
     * @brief True if overlay or live scan points are stored.
     * @return true when PendingScanCloud() is non-empty.
     */
    bool HasPendingScan() const;

    /**
     * @brief True if a non-empty local terrain cloud is stored.
     * @return true when LocalTerrainCloud() can be ingested.
     */
    bool HasLocalTerrain() const;

    /**
     * @brief True if overlay points changed since the last AcknowledgeOverlay().
     * @return Overlay dirty flag.
     */
    bool OverlayChanged() const { return overlay_changed_; }

    /**
     * @brief Clear the overlay dirty flag.
     */
    void AcknowledgeOverlay();

    /**
     * @brief Drop every stored cloud, overlay, and frame id.
     */
    void Clear();

    /**
     * @brief Subscribe to configured scan and terrain channels.
     *
     * A null node is treated as success so offline sessions can skip Autolink.
     * RGB-D is ignored because original FAR does not consume it.
     * The node is owned by PlannerServer and only borrowed here.
     *
     * @param[in] node PlannerServer Autolink node, or null.
     * @param[in] options Channel names.
     * @param[in] ingest Callback for terrain (`false`) and scan (`true`) clouds.
     * @param[in] ingest_local Callback for local terrain clouds.
     * @return false when a required reader cannot be created.
     */
    bool Start(std::shared_ptr<autolink::Node> node, const ScanHandlerOptions& options,
               const std::function<void(const automsgs::msgs::sensor_msgs::PointCloud2&, bool)>& ingest,
               const std::function<void(const automsgs::msgs::sensor_msgs::PointCloud2&)>& ingest_local = {});

private:
    std::vector<automsgs::msgs::geometry_msgs::Point> terrain_;
    std::vector<automsgs::msgs::geometry_msgs::Point> scan_;
    pcl::PointCloud<pcl::PointXYZI>::Ptr live_terrain_;
    pcl::PointCloud<pcl::PointXYZI>::Ptr live_scan_;
    pcl::PointCloud<pcl::PointXYZI>::Ptr local_terrain_;
    std::string live_terrain_frame_;
    std::string live_scan_frame_;
    std::string local_terrain_frame_;
    bool overlay_changed_ = false;
    std::shared_ptr<autolink::Node> node_;
    std::vector<std::shared_ptr<void>> readers_;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_SCAN_HANDLER_ADAPTER_HPP_
