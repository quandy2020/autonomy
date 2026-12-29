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
 * @file scan_handler_adapter.cpp
 * @brief Autolink scan and terrain cloud ingress (implementation).
 */

#include "autonomy/planning/planner/far_planner/perception/scan_handler_adapter.hpp"

#include <autolink/node/node.hpp>

#include "autonomy/planning/planner/far_planner/perception/terrain_ingress.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

void ScanHandlerAdapter::FeedPoints(const std::vector<automsgs::msgs::geometry_msgs::Point>& points,
                                    bool current_scan) {
    if (current_scan) {
        scan_ = points;
    } else {
        terrain_ = points;
    }
    overlay_changed_ = true;
}

void ScanHandlerAdapter::FeedCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud, bool current_scan,
                                   const std::string& frame_id) {
    if (current_scan) {
        live_scan_ = cloud;
        live_scan_frame_ = frame_id;
    } else {
        live_terrain_ = cloud;
        live_terrain_frame_ = frame_id;
    }
}

void ScanHandlerAdapter::FeedLocalTerrain(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud,
                                          const std::string& frame_id) {
    local_terrain_ = cloud;
    local_terrain_frame_ = frame_id;
}

pcl::PointCloud<pcl::PointXYZI>::Ptr ScanHandlerAdapter::SurroundTerrainCloud() const {
    return live_terrain_;
}

pcl::PointCloud<pcl::PointXYZI>::Ptr ScanHandlerAdapter::OverlayTerrainCloud() const {
    return TerrainIngress::PointsToCloud(terrain_, 1.0f);
}

pcl::PointCloud<pcl::PointXYZI>::Ptr ScanHandlerAdapter::PendingScanCloud() const {
    return TerrainIngress::MergeClouds(TerrainIngress::PointsToCloud(scan_, 1.0f), live_scan_);
}

bool ScanHandlerAdapter::HasSurroundTerrainCloud() const {
    return live_terrain_ && !live_terrain_->empty();
}

bool ScanHandlerAdapter::HasPendingScan() const {
    return !scan_.empty() || (live_scan_ && !live_scan_->empty());
}

bool ScanHandlerAdapter::HasLocalTerrain() const {
    return local_terrain_ && !local_terrain_->empty();
}

void ScanHandlerAdapter::AcknowledgeOverlay() {
    overlay_changed_ = false;
}

void ScanHandlerAdapter::Clear() {
    terrain_.clear();
    scan_.clear();
    live_terrain_.reset();
    live_scan_.reset();
    local_terrain_.reset();
    live_terrain_frame_.clear();
    live_scan_frame_.clear();
    local_terrain_frame_.clear();
    overlay_changed_ = true;
}

bool ScanHandlerAdapter::Start(
    std::shared_ptr<autolink::Node> node, const ScanHandlerOptions& options,
    const std::function<void(const automsgs::msgs::sensor_msgs::PointCloud2&, bool)>& ingest,
    const std::function<void(const automsgs::msgs::sensor_msgs::PointCloud2&)>& ingest_local) {
    readers_.clear();
    node_ = std::move(node);
    if (!node_) return true;
    auto subscribe_cloud = [&](const std::string& channel, auto callback) {
        if (channel.empty()) return true;
        auto reader = node_->CreateReader<automsgs::msgs::sensor_msgs::PointCloud2>(
            channel, [callback](const std::shared_ptr<automsgs::msgs::sensor_msgs::PointCloud2>& msg) {
                if (msg) callback(*msg);
            });
        if (!reader) return false;
        readers_.push_back(reader);
        return true;
    };
    if (!options.local_terrain_channel.empty() && !ingest_local) return false;
    // RGB-D is not an original FAR input. Surround terrain comes from
    // `/terrain_cloud`; RGB-D stays unused so intensity coding is not mixed.
    (void)options.rgbd_channel;
    return subscribe_cloud(options.terrain_channel,
                           [ingest](const auto& msg) { ingest(msg, false); }) &&
           subscribe_cloud(options.scan_channel,
                           [ingest](const auto& msg) { ingest(msg, true); }) &&
           subscribe_cloud(options.local_terrain_channel, ingest_local);
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
