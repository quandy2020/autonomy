/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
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
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "autonomy/perception/uast_tracker/uast_tracker_component.hpp"

#include "autonomy/common/logging.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

namespace autonomy {
namespace perception {
namespace uast {
namespace {

uint64_t StampNs() {
    return autolink::Time::Now().ToNanosecond();
}

uint64_t MessageStampNs(const automsgs::msgs::std_msgs::Header& header) {
    return static_cast<uint64_t>(header.stamp().sec()) * 1000000000ULL +
           static_cast<uint64_t>(header.stamp().nanosec());
}

void SetVector(automsgs::msgs::geometry_msgs::Vector3* out,
               const Eigen::Vector3f& value) {
    out->set_x(value.x());
    out->set_y(value.y());
    out->set_z(value.z());
}

TrackerConfig ToTrackerConfig(const proto::UastTrackerComponentConfig& options) {
    TrackerConfig config;
    config.model_path = options.model_path();
    config.backend = options.backend().empty() ? "onnx" : options.backend();
    config.camera.width = static_cast<int>(options.camera().width());
    config.camera.height = static_cast<int>(options.camera().height());
    config.camera.mask_width = static_cast<int>(options.camera().mask_width());
    config.camera.mask_height = static_cast<int>(options.camera().mask_height());
    config.camera.fx = options.camera().fx();
    config.camera.fy = options.camera().fy();
    config.camera.cx = options.camera().cx();
    config.camera.cy = options.camera().cy();
    config.camera.pitch_deg = options.camera().pitch_deg();
    // The component converts raw depth to metres before calling the tracker.
    config.depth_scale = 1.0f;
    config.min_depth = options.min_depth();
    config.max_depth = options.max_depth();
    config.velocity = options.velocity();
    config.vel_align = options.vel_align();
    config.acc_align = options.acc_align();
    config.lattice.radio_range = options.radio_range();
    config.lattice.horizon_num = static_cast<int>(options.horizon_num());
    config.lattice.vertical_num = static_cast<int>(options.vertical_num());
    config.lattice.horizon_fov_deg = options.horizon_fov_deg();
    config.lattice.vertical_fov_deg = options.vertical_fov_deg();
    config.lattice.horizon_anchor_fov_deg = options.horizon_anchor_fov_deg();
    config.lattice.vertical_anchor_fov_deg = options.vertical_anchor_fov_deg();
    config.initial_goal = Eigen::Vector3f(
        static_cast<float>(options.initial_goal().x()),
        static_cast<float>(options.initial_goal().y()),
        static_cast<float>(options.initial_goal().z()));
    config.target_radius = options.target_radius();
    config.lost_timeout = options.lost_timeout();
    config.goal_tolerance = options.goal_tolerance();
    config.enable_search = options.enable_search();
    config.map_size = static_cast<int>(options.map_size());
    config.map_resolution = options.map_resolution();
    config.search_radius = options.search_radius();
    config.search_step_deg = options.search_step_deg();
    if (options.control_rate_hz() > 1.0f) {
        config.control_dt = 1.0f / options.control_rate_hz();
    }
    return config;
}

bool ToOdometryState(const automsgs::msgs::nav_msgs::Odometry& odom,
                     OdometryState* state) {
    if (!odom.has_pose() || !odom.pose().has_pose()) {
        return false;
    }
    const auto& pose = odom.pose().pose().pose();
    state->position = Eigen::Vector3f(
        static_cast<float>(pose.position().x()),
        static_cast<float>(pose.position().y()),
        static_cast<float>(pose.position().z()));
    Eigen::Quaternionf quaternion(
        static_cast<float>(pose.orientation().w()),
        static_cast<float>(pose.orientation().x()),
        static_cast<float>(pose.orientation().y()),
        static_cast<float>(pose.orientation().z()));
    if (quaternion.norm() < 1e-6f) {
        quaternion = Eigen::Quaternionf::Identity();
    }
    state->orientation = quaternion.normalized();
    if (odom.has_twist() && odom.twist().has_twist()) {
        const auto& twist = odom.twist().twist().linear();
        state->velocity = Eigen::Vector3f(
            static_cast<float>(twist.x()), static_cast<float>(twist.y()),
            static_cast<float>(twist.z()));
    }
    return true;
}

bool EncodeImage(const cv::Mat& image, const std::string& frame_id,
                 uint64_t stamp_ns, automsgs::msgs::sensor_msgs::Image* out) {
    if (image.empty() || out == nullptr) {
        return false;
    }
    out->mutable_header()->mutable_stamp()->set_sec(
        static_cast<int64_t>(stamp_ns / 1000000000ULL));
    out->mutable_header()->mutable_stamp()->set_nanosec(
        static_cast<int32_t>(stamp_ns % 1000000000ULL));
    out->mutable_header()->set_frame_id(frame_id);
    out->set_height(static_cast<uint32_t>(image.rows));
    out->set_width(static_cast<uint32_t>(image.cols));
    out->set_encoding("bgr8");
    out->set_is_bigendian(false);
    out->set_step(static_cast<uint32_t>(image.cols * 3));
    out->set_data(image.data, static_cast<size_t>(image.total() * 3));
    return true;
}

}  // namespace

UastTrackerComponent::~UastTrackerComponent() { Clear(); }

bool UastTrackerComponent::Init() {
    if (!GetProtoConfig(&options_)) {
        AERROR << "UAST component failed to load config from '"
               << ConfigFilePath() << "'.";
        return false;
    }
    if (options_.model_path().empty()) {
        AERROR << "UAST model_path is empty.";
        return false;
    }
    frame_id_ = options_.frame_id().empty() ? "base_link" : options_.frame_id();

    tracker_ = std::make_unique<UastTracker>();
    std::string error;
    if (!tracker_->Init(ToTrackerConfig(options_), &error)) {
        AERROR << "UAST tracker init failed: " << error;
        tracker_.reset();
        return false;
    }

    control_writer_ = node_->CreateWriter<proto::UastControlCommand>(
        options_.control_topic());
    trajectory_writer_ = node_->CreateWriter<proto::UastTrajectory>(
        options_.trajectory_topic());
    preview_writer_ = node_->CreateWriter<Image>(options_.preview_topic());
    occupancy_writer_ = node_->CreateWriter<Image>(options_.occupancy_topic());
    if (!control_writer_ || !trajectory_writer_ || !preview_writer_ ||
        !occupancy_writer_) {
        AERROR << "UAST failed to create publishers.";
        Clear();
        return false;
    }

    if (!options_.target_topic().empty()) {
        target_reader_ = node_->CreateReader<Odometry>(
            options_.target_topic(),
            [this](const std::shared_ptr<Odometry>& message) {
                OnTarget(message);
            });
        if (!target_reader_) {
            AERROR << "UAST failed to create target reader.";
            Clear();
            return false;
        }
    }
    if (!options_.target_template_path().empty()) {
        std::string template_error;
        if (!target_branch_.LoadTemplate(options_.target_template_path(),
                                         &template_error)) {
            AERROR << "UAST target template failed: " << template_error;
            Clear();
            return false;
        }
        target_branch_ready_ = true;
        if (options_.rgb_topic().empty()) {
            AERROR << "UAST target template requires rgb_topic.";
            Clear();
            return false;
        }
        rgb_reader_ = node_->CreateReader<Image>(
            options_.rgb_topic(),
            [this](const std::shared_ptr<Image>& message) { OnRgb(message); });
        if (!rgb_reader_) {
            AERROR << "UAST failed to create RGB reader.";
            Clear();
            return false;
        }
    }

    running_.store(true);
    control_thread_ = std::thread(&UastTrackerComponent::ControlLoop, this);
    AINFO << "UAST tracker ready: model=" << options_.model_path()
          << " control=" << options_.control_topic();
    return true;
}

void UastTrackerComponent::OnTarget(
    const std::shared_ptr<Odometry>& target) {
    if (target == nullptr || !target->has_pose() ||
        !target->pose().has_pose()) {
        return;
    }
    const auto& position = target->pose().pose().pose().position();
    std::lock_guard<std::mutex> lock(target_mutex_);
    pending_target_ = Eigen::Vector3f(static_cast<float>(position.x()),
                                      static_cast<float>(position.y()),
                                      static_cast<float>(position.z()));
    has_pending_target_ = true;
}

void UastTrackerComponent::OnRgb(const std::shared_ptr<Image>& rgb) {
    if (rgb == nullptr || rgb->width() == 0 || rgb->height() == 0 ||
        rgb->data().empty()) {
        return;
    }
    if (rgb->encoding() != "bgr8" && rgb->encoding() != "rgb8") {
        return;
    }
    const uint32_t step = rgb->step() == 0 ? rgb->width() * 3 : rgb->step();
    cv::Mat view(static_cast<int>(rgb->height()), static_cast<int>(rgb->width()),
                 CV_8UC3, const_cast<char*>(rgb->data().data()), step);
    cv::Mat frame = view.clone();
    if (rgb->encoding() == "rgb8") {
        cv::cvtColor(frame, frame, cv::COLOR_RGB2BGR);
    }
    std::lock_guard<std::mutex> lock(rgb_mutex_);
    latest_rgb_ = std::move(frame);
}

bool UastTrackerComponent::Proc(const std::shared_ptr<Image>& depth,
                                const std::shared_ptr<Odometry>& odom) {
    if (depth == nullptr || odom == nullptr || tracker_ == nullptr) {
        return false;
    }
    OdometryState state;
    if (!ToOdometryState(*odom, &state)) {
        AWARN << "UAST odometry has no pose.";
        return false;
    }

    {
        std::lock_guard<std::mutex> lock(target_mutex_);
        if (has_pending_target_) {
            tracker_->SetGoal(pending_target_);
            has_pending_target_ = false;
        }
    }

    if (target_branch_ready_) {
        cv::Mat rgb;
        {
            std::lock_guard<std::mutex> lock(rgb_mutex_);
            rgb = latest_rgb_.clone();
        }
        if (!rgb.empty()) {
            TargetDetection detection;
            const float threshold = options_.target_match_threshold() > 0.0f
                                        ? options_.target_match_threshold()
                                        : 0.5f;
            if (target_branch_.Detect(rgb, threshold, &detection)) {
                tracker_->SetExternalDetection(detection.bbox, detection.score);
            }
        }
    }

    std::vector<float> depth_meters;
    const uint32_t width = depth->width();
    const uint32_t height = depth->height();
    const size_t count = static_cast<size_t>(width) * height;
    if (depth->encoding() == "32FC1") {
        if (depth->data().size() < count * sizeof(float)) {
            AERROR << "UAST depth buffer is too small.";
            return false;
        }
        depth_meters.resize(count);
        const uint32_t step = depth->step() == 0 ? width * 4 : depth->step();
        for (uint32_t r = 0; r < height; ++r) {
            std::memcpy(depth_meters.data() + static_cast<size_t>(r) * width,
                        depth->data().data() + static_cast<size_t>(r) * step,
                        static_cast<size_t>(width) * sizeof(float));
        }
    } else if (depth->encoding() == "16UC1") {
        if (depth->data().size() < count * sizeof(uint16_t)) {
            AERROR << "UAST depth buffer is too small.";
            return false;
        }
        depth_meters.resize(count);
        const uint32_t step = depth->step() == 0 ? width * 2 : depth->step();
        for (uint32_t r = 0; r < height; ++r) {
            const uint16_t* row = reinterpret_cast<const uint16_t*>(
                depth->data().data() + static_cast<size_t>(r) * step);
            for (uint32_t c = 0; c < width; ++c) {
                depth_meters[static_cast<size_t>(r) * width + c] =
                    static_cast<float>(row[c]) * options_.depth_scale();
            }
        }
    } else {
        AERROR << "UAST supports 32FC1 or 16UC1 depth, got "
               << depth->encoding();
        return false;
    }

    const uint64_t stamp_ns = MessageStampNs(depth->header());
    const double now_sec =
        static_cast<double>(stamp_ns) * 1e-9 + 1e-6 * frame_count_;
    std::string error;
    if (!tracker_->Update(depth_meters.data(), static_cast<int>(width),
                          static_cast<int>(height), state, now_sec, &error)) {
        AERROR << "UAST update failed: " << error;
        return false;
    }
    last_update_stamp_ns_ = stamp_ns;
    ++frame_count_;
    PublishDebug(state, stamp_ns);
    return true;
}

void UastTrackerComponent::ControlLoop() {
    const double period =
        options_.control_rate_hz() > 1.0f ? 1.0 / options_.control_rate_hz()
                                          : 0.02;
    const auto next = std::chrono::duration<double>(period);
    auto wake = std::chrono::steady_clock::now();
    while (running_.load()) {
        wake += std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            next);
        std::this_thread::sleep_until(wake);
        if (!running_.load() || tracker_ == nullptr) {
            break;
        }
        const double now_sec =
            std::chrono::duration<double>(
                std::chrono::steady_clock::now().time_since_epoch())
                .count();
        ControlCommand command;
        if (tracker_->Step(now_sec, &command)) {
            PublishControl(command, StampNs());
        }
    }
}

void UastTrackerComponent::PublishControl(const ControlCommand& command,
                                          uint64_t stamp_ns) {
    if (!control_writer_ || !control_writer_->HasReader()) {
        return;
    }
    proto::UastControlCommand message;
    message.mutable_header()->mutable_stamp()->set_sec(
        static_cast<int64_t>(stamp_ns / 1000000000ULL));
    message.mutable_header()->mutable_stamp()->set_nanosec(
        static_cast<int32_t>(stamp_ns % 1000000000ULL));
    message.mutable_header()->set_frame_id(frame_id_);
    message.set_trajectory_flag(command.ready
                                    ? proto::TRAJECTORY_STATUS_READY
                                    : proto::TRAJECTORY_STATUS_EMPTY);
    SetVector(message.mutable_position(), command.position);
    SetVector(message.mutable_velocity(), command.velocity);
    SetVector(message.mutable_acceleration(), command.acceleration);
    message.set_yaw(command.yaw);
    message.set_yaw_dot(command.yaw_dot);
    message.set_action_id(command.action_id);
    message.set_lattice_id(command.lattice_id);
    message.set_score(command.score);
    control_writer_->Write(message);
}

void UastTrackerComponent::PublishDebug(const OdometryState& odom,
                                        uint64_t stamp_ns) {
    (void)odom;
    if (frame_count_ % 2 == 0 && preview_writer_->HasReader()) {
        Image preview;
        if (EncodeImage(tracker_->preview(), frame_id_ + "_camera", stamp_ns,
                        &preview)) {
            preview_writer_->Write(preview);
        }
    }
    if (frame_count_ % 2 == 0 && occupancy_writer_->HasReader()) {
        Image occupancy;
        if (EncodeImage(tracker_->occupancy_image(), "map", stamp_ns,
                        &occupancy)) {
            occupancy_writer_->Write(occupancy);
        }
    }

    if (!trajectory_writer_->HasReader()) {
        return;
    }
    proto::UastTrajectory trajectory;
    trajectory.mutable_header()->mutable_stamp()->set_sec(
        static_cast<int64_t>(stamp_ns / 1000000000ULL));
    trajectory.mutable_header()->mutable_stamp()->set_nanosec(
        static_cast<int32_t>(stamp_ns % 1000000000ULL));
    trajectory.mutable_header()->set_frame_id(frame_id_);
    const auto& stats = tracker_->stats();
    trajectory.set_action_id(stats.action_id);
    trajectory.set_lattice_id(stats.lattice_id);
    trajectory.set_target_visible(stats.target_visible);
    trajectory.set_search_mode(stats.search_mode);
    for (const auto& endpoint : tracker_->cell_positions_world()) {
        SetVector(trajectory.add_primitive_endpoints(),
                  odom.position + endpoint);
    }
    for (float cost : tracker_->cell_costs()) {
        trajectory.add_primitive_costs(cost);
    }
    std::vector<Eigen::Vector3f> points;
    tracker_->SampleBestTrajectory(
        tracker_->config().lattice.radio_range * 2.0f /
            std::max(1e-3f, tracker_->config().velocity) / 20.0f,
        &points);
    for (const auto& point : points) {
        SetVector(trajectory.add_points(), point);
    }
    trajectory_writer_->Write(trajectory);
}

void UastTrackerComponent::Clear() {
    running_.store(false);
    if (control_thread_.joinable()) {
        control_thread_.join();
    }
    control_writer_.reset();
    trajectory_writer_.reset();
    preview_writer_.reset();
    occupancy_writer_.reset();
    target_reader_.reset();
    rgb_reader_.reset();
    tracker_.reset();
}

}  // namespace uast
}  // namespace perception
}  // namespace autonomy

AUTOLINK_REGISTER_COMPONENT(autonomy::perception::uast::UastTrackerComponent)
