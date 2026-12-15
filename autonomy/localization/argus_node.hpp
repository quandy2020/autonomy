/*
 * Copyright 2026 The Openbot Authors
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing terms.
 */

/**
 * @file argus_node.hpp
 * @brief Autolink adapter: IMU + PointCloud2 into Voxel-SLAM, Autoviz outputs.
 */

#ifndef AUTONOMY_LOCALIZATION_ARGUS_NODE_HPP_
#define AUTONOMY_LOCALIZATION_ARGUS_NODE_HPP_

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <Eigen/Geometry>

#include "sensor/point_types.hpp"

#include "autolink/autolink.hpp"
#include "autonomy/transform/buffer.hpp"

#include <automsgs/msgs/nav_msgs/odometry.pb.h>
#include <automsgs/msgs/nav_msgs/path.pb.h>
#include <automsgs/msgs/sensor_msgs/imu.pb.h>
#include <automsgs/msgs/sensor_msgs/point_cloud2.pb.h>
#include <automsgs/msgs/std_msgs/bool.pb.h>
#include <automsgs/msgs/tf2_msgs/tf_message.pb.h>

#include "slam_system_config.hpp"
#include "voxel_slam_message_adapter.hpp"
#include "voxel_slam_system.hpp"

namespace autonomy {
namespace localization {

class ArgusNode {
public:
    struct Options {
        std::string config_path;
        std::string imu_topic = "/imu";
        std::string lidar_topic = "/points";
        std::string image_topic = "/image";
        std::string map_frame = "map";
        std::string map_scan_topic = "/map_scan";
        std::string map_cmap_topic = "/map_cmap";
        std::string map_path_topic = "/map_path";
        std::string map_pmap_topic = "/map_pmap";
        std::string map_true_topic = "/map_true";
        std::string map_init_topic = "/map_init";
        std::string finish_topic = "/finish";
        std::string odom_frame = "odom";
        std::string base_frame = "base_link";
        std::string imu_frame = "imu_link";
        std::string lidar_frame = "lidar_link";
        std::string odometry_topic = "/argus/odometry";
        std::string trajectory_topic = "/argus/trajectory";
        std::string cloud_map_topic = "/argus/cloud_map";
        std::string cloud_registered_topic = "/argus/cloud_registered";
        std::string tf_topic = "/tf";
        std::uint32_t imu_queue_depth = 2048;
        std::uint32_t cloud_queue_depth = 32;
        int trajectory_max_poses = 20000;
        double map_period_sec = 1.0;
        float map_leaf_m = 0.2f;
        int map_max_points = 800000;
        int map_stride = 2;
    };

    explicit ArgusNode(Options options);
    ~ArgusNode();

    ArgusNode(const ArgusNode&) = delete;
    ArgusNode& operator=(const ArgusNode&) = delete;

    bool Start();
    // Stops input and reports whether finalization and requested output succeeded.
    bool Shutdown();

private:
    using ImuMsg = automsgs::msgs::sensor_msgs::Imu;
    using CloudMsg = automsgs::msgs::sensor_msgs::PointCloud2;
    using OdomMsg = automsgs::msgs::nav_msgs::Odometry;
    using PathMsg = automsgs::msgs::nav_msgs::Path;
    using TfMsg = automsgs::msgs::tf2_msgs::TFMessage;
    using BoolMsg = automsgs::msgs::std_msgs::Bool;

    void OnImu(const std::shared_ptr<ImuMsg>& msg);
    void OnCloud(const std::shared_ptr<CloudMsg>& msg);
    void OnFinish(const std::shared_ptr<BoolMsg>& msg);
    class MapPublisher;

    void DrainOnImuReady();
    void PublishOutputs();
    void PublishTf(double time_sec, const OdomMsg& odometry,
                   bool reset_odom = false, bool hold_odom = false);
    argus::sensor::PointCloudXYZI TransformWorldCloud(
        const argus::sensor::PointCloudXYZI& cloud,
        const automsgs::msgs::geometry_msgs::Pose& pose) const;
    void AccumulateWorldMap(const argus::sensor::PointCloudXYZI& world,
                            int stride);
    void CapCloudForPublish(argus::sensor::PointCloudXYZI* cloud);
    void OfferFullMap(double time_sec);
    void PublishWorldCloud(const argus::sensor::PointCloudXYZI& world,
                           double time_sec);
    void WriteCloud(const std::shared_ptr<autolink::Writer<CloudMsg>>& writer,
                    const argus::sensor::PointCloudXYZI& cloud,
                    double time_sec) const;
    void OfferMapCloud(MapPublisher* publisher,
                       const argus::sensor::PointCloudXYZI& cloud,
                       double time_sec, bool allow_empty = false);
    void WritePath(const std::vector<argus::vxslam::ImuState>& poses,
                   double time_sec) const;
    void RebuildTrajectoryFromSnapshots(double time_sec);
    void RefreshMapsAfterCorrection(double time_sec);
    void PublishVoxelRviz(double time_sec);

    Options options_;
    argus::app::SlamSystemConfig slam_config_;
    std::unique_ptr<argus::app::VoxelSlamSystem> system_;
    std::unique_ptr<argus::app::VoxelSlamMessageAdapter> adapter_;
    std::shared_ptr<autolink::Node> node_;
    std::shared_ptr<autolink::Writer<OdomMsg>> odom_writer_;
    std::shared_ptr<autolink::Writer<PathMsg>> trajectory_writer_;
    std::shared_ptr<autolink::Writer<CloudMsg>> map_writer_;
    std::unique_ptr<MapPublisher> map_publisher_;
    std::unique_ptr<MapPublisher> cmap_publisher_;
    std::unique_ptr<MapPublisher> pmap_publisher_;
    std::shared_ptr<autolink::Writer<CloudMsg>> registered_writer_;
    std::shared_ptr<autolink::Writer<CloudMsg>> map_scan_writer_;
    std::shared_ptr<autolink::Writer<CloudMsg>> map_cmap_writer_;
    std::shared_ptr<autolink::Writer<PathMsg>> map_path_writer_;
    std::shared_ptr<autolink::Writer<CloudMsg>> map_pmap_writer_;
    std::shared_ptr<autolink::Writer<CloudMsg>> map_true_writer_;
    std::shared_ptr<autolink::Writer<CloudMsg>> map_init_writer_;
    std::shared_ptr<autolink::Writer<TfMsg>> tf_writer_;
    std::shared_ptr<autolink::Reader<BoolMsg>> finish_reader_;
    transform::Buffer* tf_buffer_ = nullptr;
    PathMsg trajectory_;
    std::unordered_map<std::uint64_t, argus::sensor::PointType> world_voxels_;
    float world_map_leaf_m_ = 0.2f;
    std::size_t last_offered_map_points_ = 0;
    std::mutex lifecycle_mutex_;
    bool shutdown_succeeded_ = true;  // Protected by lifecycle_mutex_.
    std::mutex mutex_;
    // IMU callbacks only enqueue into SensorSync's protected queue. They must
    // remain independent of scan estimation and output serialization.
    std::mutex imu_mutex_;
    // A ready-scan notification is coalesced; the worker owns no sensor queues.
    std::mutex scan_wakeup_mutex_;
    std::condition_variable scan_wakeup_;
    std::thread ready_scan_worker_;
    bool scan_wakeup_pending_ = false;
    bool stop_scan_worker_ = true;
    std::uint64_t imu_drained_poses_ = 0;
    std::uint64_t imu_received_ = 0;
    std::uint64_t imu_accepted_ = 0;
    std::uint64_t clouds_received_ = 0;
    std::uint64_t clouds_accepted_ = 0;
    std::uint64_t odometry_published_ = 0;
    std::uint64_t odometry_write_failures_ = 0;
    double cloud_processing_seconds_ = 0.0;
    double maximum_cloud_processing_seconds_ = 0.0;
    std::atomic<bool> running_{false};
    double last_map_pub_sec_ = -1.0;
    double last_odometry_stamp_ = -1.0;
    bool have_last_pub_pose_ = false;
    double last_pub_x_ = 0.0;
    double last_pub_y_ = 0.0;
    double last_pub_z_ = 0.0;
    bool published_init_map_ = false;
    bool published_previous_map_ = false;
    int last_session_id_ = -1;
    bool have_tf_split_ = false;
    bool tf_tracking_ = false;
    bool sessions_aligned_ = false;
    Eigen::Isometry3d last_map_T_base_ = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d odom_T_base_ = Eigen::Isometry3d::Identity();
    std::string cloud_frame_id_;
};

}  // namespace localization
}  // namespace autonomy

#endif  // AUTONOMY_LOCALIZATION_ARGUS_NODE_HPP_
