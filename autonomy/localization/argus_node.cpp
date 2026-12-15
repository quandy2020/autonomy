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

#include "autonomy/localization/argus_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <optional>
#include <utility>

#include <Eigen/Geometry>

#include "autolink/common/log.hpp"
#include "autonomy/transform/buffer_utils.hpp"
#include "sensor/point_cloud_data.hpp"

namespace autonomy {
namespace localization {
namespace {

void SetStamp(automsgs::msgs::builtin_interfaces::Time* stamp, double time) {
    if (stamp == nullptr || !std::isfinite(time)) {
        return;
    }
    auto sec = static_cast<int32_t>(std::floor(time));
    auto nanosec = static_cast<uint32_t>(
        std::llround((time - static_cast<double>(sec)) * 1e9));
    if (nanosec >= 1000000000u) {
        stamp->set_sec(sec + 1);
        stamp->set_nanosec(nanosec - 1000000000u);
    } else {
        stamp->set_sec(sec);
        stamp->set_nanosec(nanosec);
    }
}

void PoseToTransform(const automsgs::msgs::geometry_msgs::Pose& pose,
                     automsgs::msgs::geometry_msgs::Transform* transform) {
    if (transform == nullptr) {
        return;
    }
    transform->mutable_translation()->set_x(pose.position().x());
    transform->mutable_translation()->set_y(pose.position().y());
    transform->mutable_translation()->set_z(pose.position().z());
    *transform->mutable_rotation() = pose.orientation();
}

bool IsUsableTfFrame(const std::string& name) {
    if (name.empty() || name == "/" || name == "NO_PARENT" || name == "\"\"") {
        return false;
    }
    std::size_t begin = 0;
    std::size_t end = name.size();
    while (begin < end && (name[begin] == ' ' || name[begin] == '"' ||
                            name[begin] == '\'' || name[begin] == '/')) {
        ++begin;
    }
    while (end > begin && (name[end - 1] == ' ' || name[end - 1] == '"' ||
                            name[end - 1] == '\'')) {
        --end;
    }
    return begin < end;
}

void PushTf(automsgs::msgs::tf2_msgs::TFMessage* message,
            transform::Buffer* buffer, double time, const std::string& parent,
            const std::string& child,
            const automsgs::msgs::geometry_msgs::Pose& pose) {
    if (message == nullptr || !IsUsableTfFrame(parent) ||
        !IsUsableTfFrame(child) || parent == child) {
        return;
    }
    automsgs::msgs::geometry_msgs::TransformStamped stamped;
    SetStamp(stamped.mutable_header()->mutable_stamp(), time);
    stamped.mutable_header()->set_frame_id(parent);
    stamped.set_child_frame_id(child);
    PoseToTransform(pose, stamped.mutable_transform());
    if (buffer != nullptr) {
        transform::ApplyTransformStampedToBuffer(buffer, stamped, "argus",
                                                 false);
    }
    *message->add_transforms() = stamped;
}

Eigen::Isometry3d PoseToIsometry(
    const automsgs::msgs::geometry_msgs::Pose& pose) {
    Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
    transform.translation() = Eigen::Vector3d(
        pose.position().x(), pose.position().y(), pose.position().z());
    transform.linear() = Eigen::Quaterniond(
                             pose.orientation().w(), pose.orientation().x(),
                             pose.orientation().y(), pose.orientation().z())
                             .normalized()
                             .toRotationMatrix();
    return transform;
}

void IsometryToPose(const Eigen::Isometry3d& transform,
                    automsgs::msgs::geometry_msgs::Pose* pose) {
    if (pose == nullptr) {
        return;
    }
    pose->mutable_position()->set_x(transform.translation().x());
    pose->mutable_position()->set_y(transform.translation().y());
    pose->mutable_position()->set_z(transform.translation().z());
    const Eigen::Quaterniond rotation(transform.linear());
    pose->mutable_orientation()->set_x(rotation.x());
    pose->mutable_orientation()->set_y(rotation.y());
    pose->mutable_orientation()->set_z(rotation.z());
    pose->mutable_orientation()->set_w(rotation.w());
}

Eigen::Isometry3d LidarToImu(const argus::app::SlamSystemConfig& config) {
    Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col)
            transform.linear()(row, col) = config.voxel_extrinsic_rotation[3 * row + col];
        transform.translation()[row] = config.voxel_extrinsic_translation[row];
    }
    return transform;
}

std::uint64_t VoxelKey(const Eigen::Vector3d& point, float leaf) {
    const double inv = 1.0 / static_cast<double>(std::max(leaf, 0.05f));
    const auto quantize = [inv](double value) {
        return static_cast<std::int64_t>(std::floor(value * inv));
    };
    const auto wrap = [](std::int64_t value) {
        return static_cast<std::uint64_t>(value) & 0x1fffffULL;
    };
    return wrap(quantize(point.x())) | (wrap(quantize(point.y())) << 21) |
           (wrap(quantize(point.z())) << 42);
}

}  // namespace

// A full map subsumes every earlier snapshot, so replace pending work
// rather than queueing an unbounded number of copies if transport is slow.
class ArgusNode::MapPublisher {
public:
    MapPublisher(std::shared_ptr<autolink::Writer<CloudMsg>> writer,
                 std::string frame_id)
        : writer_(std::move(writer)), frame_id_(std::move(frame_id)),
          worker_([this] { Run(); }) {}

    ~MapPublisher() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopping_ = true;
        }
        cv_.notify_one();
        worker_.join();
        AINFO << "Argus map publisher summary sent=" << sent_
              << " replaced=" << replaced_ << " failed=" << failed_;
    }

    void Offer(argus::sensor::PointCloudXYZI cloud, double time_sec) {
        std::optional<Snapshot> next(Snapshot{std::move(cloud), time_sec});
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (pending_) ++replaced_;
            next.swap(pending_);
        }
        cv_.notify_one();
    }

private:
    struct Snapshot {
        argus::sensor::PointCloudXYZI cloud;
        double time_sec;
    };

    void Run() {
        for (;;) {
            std::optional<Snapshot> current;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                cv_.wait(lock, [this] { return stopping_ || pending_.has_value(); });
                if (!pending_) return;
                current.swap(pending_);
            }
            try {
                CloudMsg message;
                argus::sensor::ToProto(current->cloud, &message,
                                      current->time_sec, frame_id_);
                if (writer_->Write(message)) {
                    ++sent_;
                } else {
                    ++failed_;
                }
            } catch (const std::exception& e) {
                ++failed_;
                AERROR << "Argus map publication failed: " << e.what();
            }
        }
    }

    std::shared_ptr<autolink::Writer<CloudMsg>> writer_;
    const std::string frame_id_;
    std::mutex mutex_;
    std::condition_variable cv_;
    std::optional<Snapshot> pending_;
    bool stopping_ = false;
    std::uint64_t sent_ = 0;
    std::uint64_t replaced_ = 0;
    std::uint64_t failed_ = 0;
    std::thread worker_;
};

ArgusNode::ArgusNode(Options options) : options_(std::move(options)) {}

ArgusNode::~ArgusNode() { Shutdown(); }

bool ArgusNode::Start() {
    std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
    std::scoped_lock state_lock(mutex_, imu_mutex_);
    if (running_) {
        return true;
    }
    slam_config_ = argus::app::DefaultSlamSystemConfig();
    slam_config_.pipeline = "voxel_slam";
    if (!options_.config_path.empty() &&
        !argus::app::LoadSlamSystemConfig(options_.config_path,
                                          &slam_config_)) {
        AERROR << "ArgusNode: failed to load required configuration "
               << options_.config_path;
        return false;
    }
    trajectory_.Clear();
    world_voxels_.clear();
    world_map_leaf_m_ = std::max(0.05f, options_.map_leaf_m);
    last_offered_map_points_ = 0;
    imu_received_ = imu_accepted_ = 0;
    clouds_received_ = clouds_accepted_ = 0;
    odometry_published_ = odometry_write_failures_ = 0;
    imu_drained_poses_ = 0;
    cloud_processing_seconds_ = maximum_cloud_processing_seconds_ = 0.0;
    have_last_pub_pose_ = false;
    last_session_id_ = -1;
    have_tf_split_ = false;
    tf_tracking_ = false;
    sessions_aligned_ = false;
    last_map_T_base_ = Eigen::Isometry3d::Identity();
    odom_T_base_ = Eigen::Isometry3d::Identity();
    last_map_pub_sec_ = last_odometry_stamp_ = -1.0;
    published_init_map_ = false;
    cloud_frame_id_.clear();
    system_ = std::make_unique<argus::app::VoxelSlamSystem>(slam_config_);
    if (!system_->Start()) {
        AERROR << "ArgusNode: VoxelSlamSystem::Start failed";
        system_.reset();
        return false;
    }
    adapter_ = std::make_unique<argus::app::VoxelSlamMessageAdapter>(
        system_.get());

    node_ = autolink::CreateNode("argus_node");
    if (!node_) {
        AERROR << "ArgusNode: failed to create autolink node";
        system_.reset();
        adapter_.reset();
        return false;
    }
    odom_writer_ = node_->CreateWriter<OdomMsg>(options_.odometry_topic);
    trajectory_writer_ =
        node_->CreateWriter<PathMsg>(options_.trajectory_topic);
    map_writer_ = node_->CreateWriter<CloudMsg>(options_.cloud_map_topic);
    registered_writer_ =
        node_->CreateWriter<CloudMsg>(options_.cloud_registered_topic);
    map_scan_writer_ = node_->CreateWriter<CloudMsg>(options_.map_scan_topic);
    map_cmap_writer_ = node_->CreateWriter<CloudMsg>(options_.map_cmap_topic);
    map_path_writer_ = node_->CreateWriter<PathMsg>(options_.map_path_topic);
    map_pmap_writer_ = node_->CreateWriter<CloudMsg>(options_.map_pmap_topic);
    map_true_writer_ = node_->CreateWriter<CloudMsg>(options_.map_true_topic);
    map_init_writer_ = node_->CreateWriter<CloudMsg>(options_.map_init_topic);
    tf_writer_ = node_->CreateWriter<TfMsg>(options_.tf_topic);
    system_->SetPoseObserver([this] { PublishOutputs(); });
    {
        std::lock_guard<std::mutex> wake_lock(scan_wakeup_mutex_);
        scan_wakeup_pending_ = false;
        stop_scan_worker_ = false;
    }
    try {
        if (map_writer_) {
            map_publisher_ = std::make_unique<MapPublisher>(
                map_writer_, options_.map_frame);
        }
        if (map_cmap_writer_) {
            cmap_publisher_ = std::make_unique<MapPublisher>(
                map_cmap_writer_, options_.map_frame);
        }
        if (map_pmap_writer_) {
            pmap_publisher_ = std::make_unique<MapPublisher>(
                map_pmap_writer_, options_.map_frame);
        }
        ready_scan_worker_ = std::thread([this] { DrainOnImuReady(); });
    } catch (const std::exception& error) {
        AERROR << "ArgusNode: could not start worker: " << error.what();
        map_publisher_.reset();
        cmap_publisher_.reset();
        pmap_publisher_.reset();
        node_.reset();
        adapter_.reset();
        system_.reset();
        odom_writer_.reset();
        trajectory_writer_.reset();
        map_writer_.reset();
        registered_writer_.reset();
        map_scan_writer_.reset();
        map_cmap_writer_.reset();
        map_path_writer_.reset();
        map_pmap_writer_.reset();
        map_true_writer_.reset();
        map_init_writer_.reset();
        tf_writer_.reset();
        finish_reader_.reset();
        return false;
    }

    tf_buffer_ = transform::Buffer::Instance();
    if (tf_buffer_ != nullptr) {
        tf_buffer_->Init();
    }

    auto* self = this;
    // IMU arrives in bursts during record/AutoSim playback. The default
    // latest-value queue drops the samples needed to bracket a LiDAR scan.
    autolink::ReaderConfig imu_reader;
    imu_reader.channel_name = options_.imu_topic;
    imu_reader.read_fifo = true;
    imu_reader.pending_queue_size = std::max(1u, options_.imu_queue_depth);
    imu_reader.qos_profile.set_depth(imu_reader.pending_queue_size);
    node_->CreateReader<ImuMsg>(
        imu_reader,
        [self](const std::shared_ptr<ImuMsg>& msg) { self->OnImu(msg); });
    autolink::ReaderConfig cloud_reader;
    cloud_reader.channel_name = options_.lidar_topic;
    cloud_reader.read_fifo = true;
    cloud_reader.pending_queue_size = std::max(1u, options_.cloud_queue_depth);
    cloud_reader.qos_profile.set_depth(cloud_reader.pending_queue_size);
    node_->CreateReader<CloudMsg>(
        cloud_reader,
        [self](const std::shared_ptr<CloudMsg>& msg) { self->OnCloud(msg); });
    finish_reader_ = node_->CreateReader<BoolMsg>(
        options_.finish_topic,
        [self](const std::shared_ptr<BoolMsg>& msg) { self->OnFinish(msg); });

    shutdown_succeeded_ = true;
    running_ = true;
    AINFO << "ArgusNode started (voxel_slam) config=" << options_.config_path
          << " imu=" << options_.imu_topic
          << " lidar=" << options_.lidar_topic;
    return true;
}

bool ArgusNode::Shutdown() {
    std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
    running_ = false;
    {
        std::lock_guard<std::mutex> wake_lock(scan_wakeup_mutex_);
        stop_scan_worker_ = true;
        scan_wakeup_pending_ = false;
    }
    scan_wakeup_.notify_one();
    if (ready_scan_worker_.joinable()) ready_scan_worker_.join();
    std::shared_ptr<autolink::Node> stopped_node;
    std::unique_ptr<MapPublisher> stopped_map;
    std::unique_ptr<MapPublisher> stopped_cmap;
    std::unique_ptr<MapPublisher> stopped_pmap;
    {
        std::scoped_lock state_lock(mutex_, imu_mutex_);
        if (system_ != nullptr) {
            std::string error;
            const bool finalized = system_->Stop(&error);
            shutdown_succeeded_ = finalized;
            if (!finalized) {
                AERROR << "Argus finalization failed: " << error
                       << "; final trajectory was not written";
            }
            const bool tracking_ready = system_->initialized();
            AINFO << "Argus input summary imu_received=" << imu_received_
                  << " imu_accepted=" << imu_accepted_
                  << " clouds_received=" << clouds_received_
                  << " clouds_accepted=" << clouds_accepted_
                  << " odometry_published=" << odometry_published_
                  << " odometry_write_failures=" << odometry_write_failures_
                  << " imu_drained_poses=" << imu_drained_poses_
                  << " trajectory_poses=" << system_->trajectory().size()
                  << " tracking_ready=" << tracking_ready
                  << " cloud_ms_average="
                  << (clouds_received_ ? 1000.0 * cloud_processing_seconds_ /
                                            clouds_received_ : 0.0)
                  << " cloud_ms_maximum="
                  << 1000.0 * maximum_cloud_processing_seconds_;
            if (finalized && !slam_config_.trajectory_path.empty()) {
                if (!tracking_ready) {
                    shutdown_succeeded_ = false;
                    AERROR << "Argus tracking is not ready at shutdown; "
                              "final trajectory was not written";
                } else if (!system_->WriteTrajectory(slam_config_.trajectory_path)) {
                    shutdown_succeeded_ = false;
                    AERROR << "Argus failed to write trajectory: "
                           << slam_config_.trajectory_path;
                }
            }
        }
        adapter_.reset();
        system_.reset();
        odom_writer_.reset();
        trajectory_writer_.reset();
        map_writer_.reset();
        registered_writer_.reset();
        map_scan_writer_.reset();
        map_cmap_writer_.reset();
        map_path_writer_.reset();
        map_pmap_writer_.reset();
        map_true_writer_.reset();
        map_init_writer_.reset();
        tf_writer_.reset();
        finish_reader_.reset();
        stopped_map = std::move(map_publisher_);
        stopped_cmap = std::move(cmap_publisher_);
        stopped_pmap = std::move(pmap_publisher_);
        stopped_node = std::move(node_);
    }
    // Reader shutdown removes scheduler routines. A callback waiting to check
    // running_ must be able to acquire its lock and return during removal.
    stopped_map.reset();
    stopped_cmap.reset();
    stopped_pmap.reset();
    stopped_node.reset();
    return shutdown_succeeded_;
}

void ArgusNode::OnFinish(const std::shared_ptr<BoolMsg>& msg) {
    if (!msg || !msg->data() || !running_) {
        return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (!running_ || !system_) {
        return;
    }
    system_->odometry().RequestFinishGba();
    AINFO << "Argus finish=true on " << options_.finish_topic
          << " (Voxel-SLAM rosparam set finish true)";
}

void ArgusNode::OnImu(const std::shared_ptr<ImuMsg>& msg) {
    if (!msg || !running_) return;
    {
        std::lock_guard<std::mutex> lock(imu_mutex_);
        if (!running_ || !adapter_) return;
        ++imu_received_;
        if (!adapter_->AddImu(*msg)) return;
        ++imu_accepted_;
        if (!system_->HasReadyScan()) return;
    }
    {
        std::lock_guard<std::mutex> lock(scan_wakeup_mutex_);
        if (stop_scan_worker_ || scan_wakeup_pending_) return;
        scan_wakeup_pending_ = true;
    }
    scan_wakeup_.notify_one();
}

void ArgusNode::DrainOnImuReady() {
    for (;;) {
        {
            std::unique_lock<std::mutex> lock(scan_wakeup_mutex_);
            scan_wakeup_.wait(lock, [this] {
                return stop_scan_worker_ || scan_wakeup_pending_;
            });
            if (stop_scan_worker_) return;
            scan_wakeup_pending_ = false;
        }
        // OnCloud and this worker share ownership of the estimator. No scan
        // work runs with the IMU input lock held.
        std::lock_guard<std::mutex> lock(mutex_);
        if (!running_ || !system_) continue;
        const std::size_t old_count = system_->trajectory().size();
        system_->DrainAvailableMeasurements();
        imu_drained_poses_ += system_->trajectory().size() - old_count;
    }
}

void ArgusNode::OnCloud(const std::shared_ptr<CloudMsg>& msg) {
    if (!msg || !running_) return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!running_ || !adapter_) return;
    ++clouds_received_;
    const auto begin = std::chrono::steady_clock::now();
    const auto record_duration = [this, begin] {
        const double elapsed = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - begin).count();
        cloud_processing_seconds_ += elapsed;
        maximum_cloud_processing_seconds_ =
            std::max(maximum_cloud_processing_seconds_, elapsed);
    };
    if (msg->has_header() && IsUsableTfFrame(msg->header().frame_id())) {
        cloud_frame_id_ = msg->header().frame_id();
    }
    const bool accepted = adapter_->AddScan(*msg);
    if (accepted) {
        ++clouds_accepted_;
        record_duration();
        return;
    }
    // Before Voxel-SLAM initializes, draw the raw sweep in camera_init at the
    // identity pose so TF (also identity) sits on the first lidar cloud.
    if (registered_writer_) {
        CloudMsg registered = *msg;
        registered.mutable_header()->set_frame_id(options_.map_frame);
        registered_writer_->Write(registered);
    }
    OdomMsg identity;
    identity.mutable_header()->set_frame_id(options_.map_frame);
    identity.set_child_frame_id(options_.base_frame);
    identity.mutable_pose()->mutable_pose()->mutable_pose()
            ->mutable_orientation()
            ->set_w(1.0);
    double cloud_time = 0.0;
    if (msg->has_header() && msg->header().has_stamp()) {
        *identity.mutable_header()->mutable_stamp() = msg->header().stamp();
        cloud_time = static_cast<double>(msg->header().stamp().sec()) +
                     1e-9 * static_cast<double>(msg->header().stamp().nanosec());
    }
    const int session_id =
        system_ ? system_->odometry().session_id() : last_session_id_;
    tf_tracking_ = false;
    PublishTf(cloud_time, identity, true, false);
    last_session_id_ = session_id;
    record_duration();
}

void ArgusNode::PublishOutputs() {
    if (system_ && system_->ConsumePreviousMapUpdate()) {
        published_previous_map_ = false;
        have_last_pub_pose_ = false;
        last_map_pub_sec_ = -1.0;
        sessions_aligned_ = system_->initialized();
        const double t = std::max(0.0, last_odometry_stamp_);
        RefreshMapsAfterCorrection(t);
        RebuildTrajectoryFromSnapshots(t);
    }
    if (system_ && !system_->initialized()) {
        published_init_map_ = false;
        have_last_pub_pose_ = false;
        const double t = std::max(0.0, last_odometry_stamp_);
        if (!published_previous_map_) {
            WriteCloud(map_true_writer_, system_->PreviousPathCloudSnapshot(),
                       t);
            OfferMapCloud(pmap_publisher_.get(),
                          system_->PreviousMapSnapshot(), t);
            published_previous_map_ = true;
        }
        if (last_map_pub_sec_ < 0.0 ||
            t - last_map_pub_sec_ >= options_.map_period_sec) {
            OfferFullMap(t);
        }
        OdomMsg identity;
        identity.mutable_header()->set_frame_id(options_.map_frame);
        identity.set_child_frame_id(options_.base_frame);
        identity.mutable_pose()->mutable_pose()->mutable_pose()
            ->mutable_orientation()
            ->set_w(1.0);
        tf_tracking_ = false;
        // Hold the last TF during MotionInit. Updating last_session_id_ here
        // made the first tracking pose after a degrade look like a loop jump
        // (session_id already consumed) and snapped the robot to (0,0,30).
        if (have_tf_split_ && last_map_T_base_.matrix().allFinite()) {
            OdomMsg hold;
            hold.mutable_header()->set_frame_id(options_.map_frame);
            hold.set_child_frame_id(options_.base_frame);
            SetStamp(hold.mutable_header()->mutable_stamp(), t);
            IsometryToPose(last_map_T_base_,
                           hold.mutable_pose()->mutable_pose()->mutable_pose());
            PublishTf(t, hold, false, true);
        } else {
            PublishTf(t, identity, true, false);
        }
        AINFO_EVERY(20) << "Argus MotionInit pending imu=" << imu_accepted_
                        << " clouds=" << clouds_accepted_
                        << " map_pts=" << last_offered_map_points_;
        return;
    }
    OdomMsg odometry;
    if (!adapter_->GetOdometry(&odometry, options_.map_frame,
                               options_.base_frame)) {
        PublishVoxelRviz(std::max(0.0, last_odometry_stamp_));
        return;
    }
    const double time_sec =
        static_cast<double>(odometry.header().stamp().sec()) +
        1e-9 * static_cast<double>(odometry.header().stamp().nanosec());
    // A scan may be accepted into the synchronizer while its tail IMU is
    // still pending. Do not publish the previous estimate again as a new pose.
    if (!std::isfinite(time_sec) || time_sec <= last_odometry_stamp_) {
        PublishVoxelRviz(std::max(0.0, last_odometry_stamp_));
        return;
    }
    last_odometry_stamp_ = time_sec;
    if (odom_writer_ && odom_writer_->Write(odometry)) {
        ++odometry_published_;
    } else {
        ++odometry_write_failures_;
    }
    const automsgs::msgs::geometry_msgs::Pose& pose =
        odometry.pose().pose().pose();
    const double px = pose.position().x();
    const double py = pose.position().y();
    const double pz = pose.position().z();
    bool jumped = false;
    if (have_last_pub_pose_) {
        const double dx = px - last_pub_x_;
        const double dy = py - last_pub_y_;
        const double dz = pz - last_pub_z_;
        jumped = dx * dx + dy * dy + dz * dz > 2.25;
        if (jumped) {
            AWARN_EVERY(50) << "odometry jump "
                            << std::sqrt(dx * dx + dy * dy + dz * dz)
                            << " m";
        }
    }
    have_last_pub_pose_ = true;
    last_pub_x_ = px;
    last_pub_y_ = py;
    last_pub_z_ = pz;
    const int session_id = system_->odometry().session_id();
    const bool new_session =
        last_session_id_ >= 0 && session_id != last_session_id_;
    last_session_id_ = session_id;
    const bool loop_jump = jumped && !new_session;
    if (new_session) {
        trajectory_.Clear();
        sessions_aligned_ = false;
    }
    if (loop_jump) {
        sessions_aligned_ = true;
        RefreshMapsAfterCorrection(time_sec);
        RebuildTrajectoryFromSnapshots(time_sec);
    }
    // Synchronization can complete an earlier scan during this callback.
    // Use the scan that actually produced the filter state.
    const auto* scan = system_->DeskewedScanAt(system_->odometry().x_curr().t);
    const bool due_map = last_map_pub_sec_ < 0.0 ||
                         time_sec - last_map_pub_sec_ >= options_.map_period_sec;
    if (scan != nullptr) {
        const auto world = TransformWorldCloud(*scan, pose);
        PublishWorldCloud(world, time_sec);
    }
    if (trajectory_writer_ && !jumped) {
        trajectory_.mutable_header()->set_frame_id(options_.map_frame);
        *trajectory_.mutable_header()->mutable_stamp() =
            odometry.header().stamp();
        auto* stamped = trajectory_.add_poses();
        *stamped->mutable_header() = odometry.header();
        *stamped->mutable_pose() = pose;
        const int cap = std::max(2, options_.trajectory_max_poses);
        while (trajectory_.poses_size() > cap) {
            trajectory_.mutable_poses()->DeleteSubrange(0, 1);
        }
    }
    if (due_map) {
        PublishVoxelRviz(time_sec);
        if (trajectory_writer_) {
            trajectory_writer_->Write(trajectory_);
        }
        OfferFullMap(time_sec);
        last_map_pub_sec_ = time_sec;
    }
    const bool first_tracking = !tf_tracking_;
    tf_tracking_ = true;
    PublishTf(time_sec, odometry, new_session || first_tracking, loop_jump);
        AINFO_EVERY(20) << "Argus tracking t=" << time_sec << " p=(" << px << ","
                    << py << "," << pz << ") odom=" << odometry_published_
                    << " clouds=" << clouds_accepted_
                    << " map_pts=" << last_offered_map_points_
                    << " session=" << system_->odometry().session_id()
                    << " prev=" << system_->odometry().previous_session_count()
                    << " degrade=" << system_->odometry().degrade_count();
}

void ArgusNode::WriteCloud(
    const std::shared_ptr<autolink::Writer<CloudMsg>>& writer,
    const argus::sensor::PointCloudXYZI& cloud, double time_sec) const {
    if (!writer || cloud.empty()) {
        return;
    }
    CloudMsg message;
    argus::sensor::ToProto(cloud, &message, time_sec, options_.map_frame);
    writer->Write(message);
}

void ArgusNode::OfferMapCloud(
    MapPublisher* publisher, const argus::sensor::PointCloudXYZI& cloud,
    double time_sec, bool allow_empty) {
    if (publisher == nullptr || (cloud.empty() && !allow_empty)) {
        return;
    }
    argus::sensor::PointCloudXYZI capped = cloud;
    CapCloudForPublish(&capped);
    publisher->Offer(std::move(capped), time_sec);
}

void ArgusNode::RebuildTrajectoryFromSnapshots(double time_sec) {
    if (!system_) {
        return;
    }
    const auto poses = system_->PathSnapshot();
    WritePath(poses, time_sec);
    if (!trajectory_writer_) {
        return;
    }
    trajectory_.Clear();
    trajectory_.mutable_header()->set_frame_id(options_.map_frame);
    SetStamp(trajectory_.mutable_header()->mutable_stamp(), time_sec);
    for (const auto& state : poses) {
        if (!state.p.allFinite()) {
            continue;
        }
        auto* stamped = trajectory_.add_poses();
        SetStamp(stamped->mutable_header()->mutable_stamp(),
                 std::isfinite(state.t) ? state.t : time_sec);
        stamped->mutable_header()->set_frame_id(options_.map_frame);
        auto* pose = stamped->mutable_pose();
        pose->mutable_position()->set_x(state.p.x());
        pose->mutable_position()->set_y(state.p.y());
        pose->mutable_position()->set_z(state.p.z());
        const Eigen::Quaterniond rotation(state.R);
        pose->mutable_orientation()->set_x(rotation.x());
        pose->mutable_orientation()->set_y(rotation.y());
        pose->mutable_orientation()->set_z(rotation.z());
        pose->mutable_orientation()->set_w(rotation.w());
    }
    trajectory_writer_->Write(trajectory_);
}

void ArgusNode::RefreshMapsAfterCorrection(double time_sec) {
    if (!system_) {
        return;
    }
    world_voxels_.clear();
    world_map_leaf_m_ = std::max(0.05f, options_.map_leaf_m);
    published_previous_map_ = false;
    const auto pmap = system_->PreviousMapSnapshot();
    if (sessions_aligned_) {
        OfferMapCloud(cmap_publisher_.get(), system_->CurrentMapSnapshot(),
                      time_sec, true);
    } else {
        OfferMapCloud(cmap_publisher_.get(), {}, time_sec, true);
    }
    OfferMapCloud(pmap_publisher_.get(), pmap, time_sec);
    if (!pmap.empty()) {
        WriteCloud(map_true_writer_, system_->PreviousPathCloudSnapshot(),
                   time_sec);
        published_previous_map_ = true;
    }
    OfferFullMap(time_sec);
}

void ArgusNode::WritePath(
    const std::vector<argus::vxslam::ImuState>& poses,
    double time_sec) const {
    if (!map_path_writer_) {
        return;
    }
    PathMsg path;
    SetStamp(path.mutable_header()->mutable_stamp(), time_sec);
    path.mutable_header()->set_frame_id(options_.map_frame);
    for (const auto& state : poses) {
        if (!state.p.allFinite()) {
            continue;
        }
        auto* stamped = path.add_poses();
        SetStamp(stamped->mutable_header()->mutable_stamp(),
                 std::isfinite(state.t) ? state.t : time_sec);
        stamped->mutable_header()->set_frame_id(options_.map_frame);
        auto* pose = stamped->mutable_pose();
        pose->mutable_position()->set_x(state.p.x());
        pose->mutable_position()->set_y(state.p.y());
        pose->mutable_position()->set_z(state.p.z());
        const Eigen::Quaterniond rotation(state.R);
        pose->mutable_orientation()->set_x(rotation.x());
        pose->mutable_orientation()->set_y(rotation.y());
        pose->mutable_orientation()->set_z(rotation.z());
        pose->mutable_orientation()->set_w(rotation.w());
    }
    map_path_writer_->Write(path);
}

void ArgusNode::PublishVoxelRviz(double time_sec) {
    if (!system_) {
        return;
    }
    WritePath(system_->PathSnapshot(), time_sec);
    // Current session keyframes + live window. Autoviz Decay cannot stack
    // Voxel-SLAM's 1-frame pub_localmap (queue cap 64 ≈ 6 s). Same period as
    // /argus/cloud_map so SHM is not filled at scan rate.
    if (last_map_pub_sec_ < 0.0 ||
        time_sec - last_map_pub_sec_ >= options_.map_period_sec) {
        OfferMapCloud(cmap_publisher_.get(), system_->CurrentMapSnapshot(),
                      time_sec);
    }
    if (!published_previous_map_) {
        WriteCloud(map_true_writer_, system_->PreviousPathCloudSnapshot(),
                   time_sec);
        OfferMapCloud(pmap_publisher_.get(), system_->PreviousMapSnapshot(),
                      time_sec);
        published_previous_map_ = true;
    }
    if (!published_init_map_ && system_->initialized()) {
        WriteCloud(map_init_writer_, system_->LocalMapSnapshot(), time_sec);
        published_init_map_ = true;
    }
}

argus::sensor::PointCloudXYZI ArgusNode::TransformWorldCloud(
    const argus::sensor::PointCloudXYZI& cloud,
    const automsgs::msgs::geometry_msgs::Pose& pose) const {
    argus::sensor::PointCloudXYZI world = cloud;
    const Eigen::Isometry3d world_from_lidar =
        PoseToIsometry(pose) * LidarToImu(slam_config_);
    for (auto& point : world.points) {
        if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
            !std::isfinite(point.z)) continue;
        const Eigen::Vector3d mapped =
            world_from_lidar * Eigen::Vector3d(point.x, point.y, point.z);
        point.x = static_cast<float>(mapped.x());
        point.y = static_cast<float>(mapped.y());
        point.z = static_cast<float>(mapped.z());
    }
    return world;
}

void ArgusNode::PublishWorldCloud(const argus::sensor::PointCloudXYZI& world,
                                 double time_sec) {
    if (!registered_writer_) return;
    argus::sensor::PointCloudXYZI valid;
    valid.reserve(world.size());
    for (const auto& point : world.points) {
        if (std::isfinite(point.x) && std::isfinite(point.y) &&
            std::isfinite(point.z)) valid.push_back(point);
    }
    CloudMsg registered;
    argus::sensor::ToProto(valid, &registered, time_sec, options_.map_frame);
    registered_writer_->Write(registered);
    if (map_scan_writer_) {
        map_scan_writer_->Write(registered);
    }
}

void ArgusNode::CapCloudForPublish(argus::sensor::PointCloudXYZI* cloud) {
    if (cloud == nullptr || cloud->empty()) {
        return;
    }
    const int cap = std::max(1, options_.map_max_points);
    if (static_cast<int>(cloud->size()) <= cap) {
        return;
    }
    // One-pass voxel at the coarsest display leaf. Do not rebuild
    // world_voxels_ or log coarsen on the LIO thread every map period —
    // that stalled matching and tripped degrade_bound.
    constexpr float kLeaf = 0.4f;
    std::unordered_map<std::uint64_t, argus::sensor::PointType> voxels;
    voxels.reserve(static_cast<std::size_t>(cap));
    for (const auto& point : cloud->points) {
        if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
            !std::isfinite(point.z)) {
            continue;
        }
        const std::uint64_t key =
            VoxelKey(Eigen::Vector3d(point.x, point.y, point.z), kLeaf);
        if (static_cast<int>(voxels.size()) >= cap &&
            voxels.find(key) == voxels.end()) {
            continue;
        }
        voxels[key] = point;
    }
    cloud->clear();
    cloud->reserve(voxels.size());
    for (const auto& voxel : voxels) {
        cloud->push_back(voxel.second);
    }
    if (static_cast<int>(cloud->size()) <= cap) {
        return;
    }
    argus::sensor::PointCloudXYZI sampled;
    const int step = std::max(
        1, (static_cast<int>(cloud->size()) + cap - 1) / cap);
    sampled.reserve(static_cast<std::size_t>(cap));
    for (std::size_t i = 0; i < cloud->size();
         i += static_cast<std::size_t>(step)) {
        sampled.push_back(cloud->points[i]);
    }
    *cloud = std::move(sampled);
}

void ArgusNode::OfferFullMap(double time_sec) {
    if (!map_publisher_ || !system_) {
        return;
    }
    argus::sensor::PointCloudXYZI map;
    if (sessions_aligned_) {
        map = system_->GlobalMapSnapshot();
    } else if (system_->odometry().previous_session_count() == 0) {
        map = system_->CurrentMapSnapshot();
    } else {
        map = system_->PreviousMapSnapshot();
    }
    if (map.empty()) {
        return;
    }
    CapCloudForPublish(&map);
    last_offered_map_points_ = map.size();
    map_publisher_->Offer(std::move(map), time_sec);
    last_map_pub_sec_ = time_sec;
}

void ArgusNode::AccumulateWorldMap(const argus::sensor::PointCloudXYZI& world,
                                   int stride) {
    stride = std::max(1, stride);
    const auto coarsen = [this]() -> bool {
        const float next_leaf = std::min(0.4f, world_map_leaf_m_ * 2.0f);
        if (next_leaf <= world_map_leaf_m_ + 1e-4f) {
            return false;
        }
        world_map_leaf_m_ = next_leaf;
        std::unordered_map<std::uint64_t, argus::sensor::PointType> next;
        next.reserve(world_voxels_.size() / 2 + 1);
        for (const auto& voxel : world_voxels_) {
            next.emplace(
                VoxelKey(Eigen::Vector3d(voxel.second.x, voxel.second.y,
                                         voxel.second.z),
                         world_map_leaf_m_),
                voxel.second);
        }
        world_voxels_.swap(next);
        AINFO << "Argus world map coarsened leaf=" << world_map_leaf_m_
              << " voxels=" << world_voxels_.size();
        return true;
    };
    const int cap = options_.map_max_points;
    for (std::size_t index = 0; index < world.points.size(); index += stride) {
        const auto& point = world.points[index];
        if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
            !std::isfinite(point.z)) continue;
        const std::uint64_t key =
            VoxelKey(Eigen::Vector3d(point.x, point.y, point.z),
                     world_map_leaf_m_);
        if (cap > 0 &&
            static_cast<int>(world_voxels_.size()) >= cap &&
            world_voxels_.find(key) == world_voxels_.end()) {
            while (static_cast<int>(world_voxels_.size()) >= cap && coarsen()) {
            }
            if (static_cast<int>(world_voxels_.size()) >= cap &&
                world_voxels_.find(key) == world_voxels_.end()) {
                continue;
            }
        }
        world_voxels_[key] = point;
    }
}

void ArgusNode::PublishTf(double time_sec, const OdomMsg& odometry,
                          bool reset_odom, bool hold_odom) {
    if (!tf_writer_) {
        return;
    }
    TfMsg tf;
    automsgs::msgs::geometry_msgs::Pose identity;
    identity.mutable_orientation()->set_w(1.0);
    const bool tracking = system_ && system_->initialized();
    Eigen::Isometry3d map_T_base =
        PoseToIsometry(odometry.pose().pose().pose());
    if (!tracking) {
        map_T_base = Eigen::Isometry3d::Identity();
        reset_odom = true;
    }
    if (!have_tf_split_ || reset_odom ||
        !map_T_base.matrix().allFinite()) {
        odom_T_base_ = map_T_base.matrix().allFinite()
                           ? map_T_base
                           : Eigen::Isometry3d::Identity();
        have_tf_split_ = true;
    } else if (!hold_odom && last_map_T_base_.matrix().allFinite()) {
        odom_T_base_ =
            odom_T_base_ * (last_map_T_base_.inverse() * map_T_base);
        odom_T_base_.linear() =
            Eigen::Quaterniond(odom_T_base_.linear())
                .normalized()
                .toRotationMatrix();
    }
    if (map_T_base.matrix().allFinite()) {
        last_map_T_base_ = map_T_base;
    }
    const Eigen::Isometry3d map_T_odom =
        (map_T_base.matrix().allFinite() && odom_T_base_.matrix().allFinite())
            ? map_T_base * odom_T_base_.inverse()
            : Eigen::Isometry3d::Identity();
    automsgs::msgs::geometry_msgs::Pose map_to_odom;
    automsgs::msgs::geometry_msgs::Pose odom_to_base;
    IsometryToPose(map_T_odom, &map_to_odom);
    IsometryToPose(odom_T_base_, &odom_to_base);
    // Avia Autoviz FixedFrame is camera_init. Root the robot chain there so
    // imu_link / livox_frame are descendants: map → camera_init → odom →
    // base_link → imu_link → livox_frame. Sibling map→odom + map→camera_init
    // left livox at the origin while imu followed odometry.
    constexpr const char kMapRoot[] = "map";
    const std::string& world =
        IsUsableTfFrame(options_.map_frame) ? options_.map_frame : kMapRoot;
    if (world != kMapRoot && world != options_.odom_frame &&
        world != options_.base_frame) {
        PushTf(&tf, tf_buffer_, time_sec, kMapRoot, world, identity);
    }
    const std::string& odom_parent = world;
    // REP-105: loop jumps live in map_frame→odom; odom→base_link stays
    // continuous.
    PushTf(&tf, tf_buffer_, time_sec, odom_parent, options_.odom_frame,
           map_to_odom);
    PushTf(&tf, tf_buffer_, time_sec, options_.odom_frame, options_.base_frame,
           odom_to_base);
    if (options_.imu_frame != options_.base_frame) {
        PushTf(&tf, tf_buffer_, time_sec, options_.base_frame, options_.imu_frame,
               identity);
    }
    const Eigen::Isometry3d mount =
        tracking ? LidarToImu(slam_config_) : Eigen::Isometry3d::Identity();
    automsgs::msgs::geometry_msgs::Pose lidar_mount;
    lidar_mount.mutable_position()->set_x(mount.translation().x());
    lidar_mount.mutable_position()->set_y(mount.translation().y());
    lidar_mount.mutable_position()->set_z(mount.translation().z());
    const Eigen::Quaterniond mount_rotation(mount.linear());
    lidar_mount.mutable_orientation()->set_x(mount_rotation.x());
    lidar_mount.mutable_orientation()->set_y(mount_rotation.y());
    lidar_mount.mutable_orientation()->set_z(mount_rotation.z());
    lidar_mount.mutable_orientation()->set_w(mount_rotation.w());
    const std::string& lidar_parent =
        options_.imu_frame == options_.base_frame ? options_.base_frame
                                                  : options_.imu_frame;
    PushTf(&tf, tf_buffer_, time_sec, lidar_parent, options_.lidar_frame,
           lidar_mount);
    if (IsUsableTfFrame(cloud_frame_id_) &&
        cloud_frame_id_ != options_.lidar_frame &&
        cloud_frame_id_ != lidar_parent &&
        cloud_frame_id_ != options_.base_frame) {
        PushTf(&tf, tf_buffer_, time_sec, options_.lidar_frame, cloud_frame_id_,
               identity);
    }
    if (tf.transforms_size() > 0) {
        tf_writer_->Write(tf);
    }
}

}  // namespace localization
}  // namespace autonomy
