/*
 * Copyright 2026 Autodriver contributors duyongquan (quandy2020@126.com)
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
 * @file publisher.cpp
 * @brief Autolink bridge that publishes sensor samples to configured channels
 *        (implementation).
 */

#include "autodriver/bridge/publisher.hpp"

#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "autodriver/bridge/channels.hpp"
#include "autodriver/driver_params.hpp"
#include "autodriver/sensor_traits.hpp"
#include "autolink/autolink.hpp"
#include "autolink/base/rw_lock_guard.hpp"
#include "autolink/common/log.hpp"
#include "autolink/node/writer.hpp"
#include "autolink/proto/role_attributes.pb.h"
#include <automsgs/msgs/sensor_msgs/camera_info.pb.h>

namespace autodriver {
namespace bridge {
namespace {

using AtomicRWLock = autolink::base::AtomicRWLock;
using ReadLock = autolink::base::ReadLockGuard<AtomicRWLock>;
using WriteLock = autolink::base::WriteLockGuard<AtomicRWLock>;

// Default Autolink writer queue depth for sensor publishers.
constexpr int kWriterDepth = 10;

/**
 * @brief Builds RoleAttributes with keep-last QoS for a channel name.
 * @param[in] channel Autolink channel name for the writer.
 * @return RoleAttributes with HISTORY_KEEP_LAST QoS.
 */
autolink::proto::RoleAttributes WriterAttr(std::string_view channel) {
    autolink::proto::RoleAttributes attr;
    attr.set_channel_name(std::string(channel));
    auto* qos = attr.mutable_qos_profile();
    qos->set_history(autolink::proto::QosHistoryPolicy::HISTORY_KEEP_LAST);
    qos->set_depth(kWriterDepth);
    return attr;
}

/**
 * @brief Returns configured channels or a default derived from sensor metadata.
 * @param[in] sensor Sensor config (may list channels).
 * @param[in] type Sensor type used for the default channel.
 * @return Configured channels, or a single default channel name.
 */
std::vector<std::string> ResolvePublishChannels(
    const Config::Sensor& sensor, SensorType type) {
    if (!sensor.channels.empty()) {
        return sensor.channels;
    }
    const std::string stream = hardware::GetString(sensor.params, "stream");
    return {ResolveChannel("", sensor.id, type, stream)};
}

}  // namespace

Publisher::Publisher(std::string node_name, std::size_t async_queue_capacity)
    : node_name_(std::move(node_name)),
      async_capacity_(async_queue_capacity == 0 ? 1 : async_queue_capacity) {}

Publisher::Publisher(std::shared_ptr<autolink::Node> external_node,
                     std::size_t async_queue_capacity)
    : node_name_(external_node ? external_node->Name() : "autodriver"),
      node_(std::move(external_node)),
      async_capacity_(async_queue_capacity == 0 ? 1 : async_queue_capacity) {}

Publisher::~Publisher() {
    StopPublishThreads();
    WriteLock lock(lock_);
    writers_.clear();
    diagnostics_writer_.reset();
    node_.reset();
}

Publisher::LaneIndex Publisher::LaneForSensorType(SensorType type) {
    switch (type) {
        case SensorType::kCamera:
        case SensorType::kLidar3d:
            return kHighBandwidthLane;
        default:
            return kLowLatencyLane;
    }
}

bool Publisher::Initialize() {
    if (!node_) {
        node_ = autolink::CreateNode(node_name_);
        if (!node_) {
            AERROR << "CreateNode failed: " << node_name_;
            return false;
        }
    }
    EnsurePublishThreads();
    return true;
}

void Publisher::EnsurePublishThreads() {
    for (std::size_t i = 0; i < kLaneCount; ++i) {
        PublishLane& lane = lanes_[i];
        if (lane.running.exchange(true)) {
            continue;
        }
        lane.worker = std::thread([this, i]() { PublishLoop(i); });
    }
}

void Publisher::StopPublishThreads() {
    for (std::size_t i = 0; i < kLaneCount; ++i) {
        PublishLane& lane = lanes_[i];
        if (!lane.running.exchange(false)) {
            continue;
        }
        lane.cv.notify_all();
        if (lane.worker.joinable()) {
            lane.worker.join();
        }
        std::lock_guard<std::mutex> lock(lane.mutex);
        lane.slots.clear();
        lane.ready_ids.clear();
    }
}

void Publisher::PublishLoop(std::size_t lane_idx) {
    PublishLane& lane = lanes_[lane_idx];
    while (lane.running.load()) {
        PendingSample pending;
        {
            std::unique_lock<std::mutex> lock(lane.mutex);
            lane.cv.wait(lock, [&lane]() {
                return !lane.ready_ids.empty() || !lane.running.load();
            });
            if (lane.ready_ids.empty()) {
                continue;
            }
            // Round-robin across ready sensors so one high-rate sensor never
            // starves others sharing the same lane.
            const SensorId sensor_id = std::move(lane.ready_ids.front());
            lane.ready_ids.pop_front();
            auto slot_it = lane.slots.find(sensor_id);
            if (slot_it == lane.slots.end() || slot_it->second.queue.empty()) {
                if (slot_it != lane.slots.end()) {
                    slot_it->second.in_ready_list = false;
                }
                continue;
            }
            SensorSlot& slot = slot_it->second;
            pending = std::move(slot.queue.front());
            slot.queue.pop_front();
            if (!slot.queue.empty()) {
                lane.ready_ids.push_back(sensor_id);
            } else {
                slot.in_ready_list = false;
            }
        }
        if (pending.write && pending.sample) {
            pending.write(pending.sample);
        }
    }
}

void Publisher::RegisterWriter(const SensorId& id, SensorType type,
                               WriteFn fanout) {
    const LaneIndex lane_idx = LaneForSensorType(type);
    {
        WriteLock lock(lock_);
        writers_[id] = WriterEntry{std::move(fanout), lane_idx};
    }
    PublishLane& lane = lanes_[lane_idx];
    std::lock_guard<std::mutex> lock(lane.mutex);
    lane.slots[id];
}

bool Publisher::HandleSensorAttach(const Config::Sensor& sensor, SensorType type) {
    if (!Initialize()) {
        return false;
    }
    switch (type) {
        case SensorType::kImu:
            return OpenTypedWriter<SensorType::kImu>(sensor);
        case SensorType::kGps:
            return OpenTypedWriter<SensorType::kGps>(sensor);
        case SensorType::kCamera:
            return OpenCameraWriters(sensor);
        case SensorType::kLidar2d:
            return OpenTypedWriter<SensorType::kLidar2d>(sensor);
        case SensorType::kLidar3d:
            return OpenLidar3dWriters(sensor);
        case SensorType::kRangeFinder:
            return OpenTypedWriter<SensorType::kRangeFinder>(sensor);
        case SensorType::kWheelOdometry:
            return OpenTypedWriter<SensorType::kWheelOdometry>(sensor);
        case SensorType::kRadar:
            return OpenRadarWriters(sensor);
        case SensorType::kMicrophone:
            return OpenTypedWriter<SensorType::kMicrophone>(sensor);
    }
    AERROR << "unknown sensor type for " << sensor.id;
    return false;
}

void Publisher::HandleSensorDetach(const SensorId& id) {
    LaneIndex lane_idx = kLowLatencyLane;
    bool found = false;
    {
        WriteLock lock(lock_);
        const auto it = writers_.find(id);
        if (it != writers_.end()) {
            lane_idx = it->second.lane;
            found = true;
            writers_.erase(it);
        }
    }
    if (found) {
        PublishLane& lane = lanes_[lane_idx];
        std::lock_guard<std::mutex> lock(lane.mutex);
        lane.slots.erase(id);
    }
}

void Publisher::HandleSensorSample(std::shared_ptr<SensorSample> sample) {
    if (!sample) {
        return;
    }
    // Resolve WriteFn + lane under a short read lock; enqueue per-sensor.
    WriteFn write;
    LaneIndex lane_idx = kLowLatencyLane;
    const SensorId id = sample->id();
    {
        ReadLock lock(lock_);
        const auto it = writers_.find(id);
        if (it == writers_.end()) {
            return;
        }
        write = it->second.write;
        lane_idx = it->second.lane;
    }

    std::uint64_t sensor_drops = 0;
    PublishLane& lane = lanes_[lane_idx];
    {
        std::lock_guard<std::mutex> lock(lane.mutex);
        SensorSlot& slot = lane.slots[id];
        if (slot.queue.size() >= async_capacity_) {
            slot.queue.pop_front();
            ++slot.dropped_count;
            sensor_drops = slot.dropped_count;
            total_dropped_.fetch_add(1, std::memory_order_relaxed);
        }
        slot.queue.push_back(PendingSample{std::move(write), std::move(sample)});
        if (!slot.in_ready_list) {
            slot.in_ready_list = true;
            lane.ready_ids.push_back(id);
        }
    }
    lane.cv.notify_one();

    if (sensor_drops == 1 || (sensor_drops > 0 && sensor_drops % 100 == 0)) {
        AWARN << "publisher queue overflow for " << id
              << " (capacity=" << async_capacity_
              << ", dropped=" << sensor_drops << ")";
    }
}

std::uint64_t Publisher::DroppedCount(const SensorId& id) const {
    for (const PublishLane& lane : lanes_) {
        std::lock_guard<std::mutex> lock(lane.mutex);
        const auto it = lane.slots.find(id);
        if (it != lane.slots.end()) {
            return it->second.dropped_count;
        }
    }
    return 0;
}

void Publisher::SetDiagnosticsChannel(std::string channel) {
    if (!channel.empty()) {
        diagnostics_channel_ = std::move(channel);
    }
}

void Publisher::HandleDiagnostic(
    const diagnostics::DiagnosticSnapshot& snapshot) {
    if (!Initialize()) {
        return;
    }
    std::shared_ptr<
        autolink::Writer<automsgs::msgs::diagnostic_msgs::DiagnosticArray>>
        writer;
    {
        WriteLock lock(lock_);
        if (!diagnostics_writer_) {
            diagnostics_writer_ = node_->CreateWriter<
                automsgs::msgs::diagnostic_msgs::DiagnosticArray>(
                WriterAttr(diagnostics_channel_));
            if (!diagnostics_writer_) {
                AERROR << "CreateWriter failed on " << diagnostics_channel_;
                return;
            }
        }
        writer = diagnostics_writer_;
    }
    auto array =
        std::make_shared<automsgs::msgs::diagnostic_msgs::DiagnosticArray>();
    auto* status = array->add_status();
    switch (snapshot.status) {
        case diagnostics::DeviceStatus::kOk:
            status->set_level(
                automsgs::msgs::diagnostic_msgs::DiagnosticStatus::OK);
            break;
        case diagnostics::DeviceStatus::kDisconnected:
            status->set_level(
                automsgs::msgs::diagnostic_msgs::DiagnosticStatus::STALE);
            break;
        case diagnostics::DeviceStatus::kError:
            status->set_level(
                automsgs::msgs::diagnostic_msgs::DiagnosticStatus::ERROR);
            break;
    }
    status->set_name(snapshot.id);
    status->set_hardware_id(snapshot.id);
    status->set_message(snapshot.message);
    if (snapshot.sample_count > 0) {
        auto* kv = status->add_values();
        kv->set_key("sample_count");
        kv->set_value(std::to_string(snapshot.sample_count));
    }
    const std::uint64_t dropped = DroppedCount(snapshot.id);
    if (dropped > 0) {
        auto* kv = status->add_values();
        kv->set_key("dropped_samples");
        kv->set_value(std::to_string(dropped));
    }
    if (writer) {
        writer->Write(array);
    }
}

bool Publisher::OpenCameraWriters(const Config::Sensor& sensor) {
    using Traits = SensorTraits<SensorType::kCamera>;
    using Sample = CameraFrame;
    using Message = typename Traits::Message;
    const std::vector<std::string> channels =
        ResolvePublishChannels(sensor, SensorType::kCamera);
    if (channels.empty()) {
        AERROR << "no publish channel for " << sensor.id;
        return false;
    }

    using CameraInfo = automsgs::msgs::sensor_msgs::CameraInfo;
    using CameraInfoWriter = std::shared_ptr<autolink::Writer<CameraInfo>>;

    struct ChannelWriters {
        std::shared_ptr<autolink::Writer<Message>> image;
        CameraInfoWriter camera_info;
        std::string camera_info_channel;
    };

    std::vector<ChannelWriters> channel_writers;
    channel_writers.reserve(channels.size());
    std::string joined;
    for (const std::string& channel : channels) {
        auto image_writer = node_->CreateWriter<Message>(WriterAttr(channel));
        if (!image_writer) {
            AERROR << "CreateWriter failed on " << channel;
            return false;
        }
        ChannelWriters writers;
        writers.image = std::move(image_writer);
        writers.camera_info_channel = CameraInfoChannelForImage(channel);
        writers.camera_info =
            node_->CreateWriter<CameraInfo>(
                WriterAttr(writers.camera_info_channel));
        if (!writers.camera_info) {
            AERROR << "CreateWriter failed on "
                   << writers.camera_info_channel;
            return false;
        }
        channel_writers.push_back(std::move(writers));
        if (!joined.empty()) {
            joined += ", ";
        }
        joined += channel;
        if (!channel_writers.back().camera_info_channel.empty()) {
            joined += " + " + channel_writers.back().camera_info_channel;
        }
    }

    WriteFn fanout =
        [channel_writers = std::move(channel_writers)](
            const std::shared_ptr<SensorSample>& sample) {
            if (!sample) {
                return;
            }
            auto& data = static_cast<Sample&>(*sample);
            const auto image =
                std::shared_ptr<Message>(sample, &data.msg);
            for (const ChannelWriters& writers : channel_writers) {
                writers.image->Write(image);
                if (writers.camera_info && data.has_camera_info) {
                    auto info = std::make_shared<CameraInfo>(data.camera_info);
                    info->mutable_header()->mutable_stamp()->CopyFrom(
                        data.msg.header().stamp());
                    if (!data.frame_id.empty()) {
                        info->mutable_header()->set_frame_id(data.frame_id);
                    }
                    writers.camera_info->Write(info);
                }
            }
        };

    RegisterWriter(sensor.id, SensorType::kCamera, std::move(fanout));
    AINFO << "writer " << sensor.id << " -> " << joined;
    return true;
}

bool Publisher::OpenLidar3dWriters(const Config::Sensor& sensor) {
    using CloudTraits = SensorTraits<SensorType::kLidar3d>;
    using CloudSample = typename CloudTraits::Sample;
    using CloudMessage = typename CloudTraits::Message;
    using ImuMessage = automsgs::msgs::sensor_msgs::Imu;

    const std::vector<std::string> channels =
        ResolvePublishChannels(sensor, SensorType::kLidar3d);
    if (channels.empty()) {
        AERROR << "no publish channel for " << sensor.id;
        return false;
    }

    const bool send_imu =
        hardware::ParseBool(sensor.params, "send_imu",
                            hardware::ParseBool(sensor.params, "send_imu_ros",
                                                false));
    std::string imu_channel = hardware::GetString(
        sensor.params, "imu_channel",
        hardware::GetString(sensor.params, "ros_send_imu_topic", ""));
    if (imu_channel.empty() && send_imu && !channels.empty()) {
        imu_channel = LidarImuChannelForPoints(channels.front());
    }
    const bool open_imu = send_imu && !imu_channel.empty();

    std::vector<std::shared_ptr<autolink::Writer<CloudMessage>>> cloud_writers;
    cloud_writers.reserve(channels.size());
    std::string joined;
    for (const std::string& channel : channels) {
        auto writer = node_->CreateWriter<CloudMessage>(WriterAttr(channel));
        if (!writer) {
            AERROR << "CreateWriter failed on " << channel;
            return false;
        }
        cloud_writers.push_back(std::move(writer));
        if (!joined.empty()) {
            joined += ", ";
        }
        joined += channel;
    }

    std::shared_ptr<autolink::Writer<ImuMessage>> imu_writer;
    if (open_imu) {
        imu_writer = node_->CreateWriter<ImuMessage>(WriterAttr(imu_channel));
        if (!imu_writer) {
            AERROR << "CreateWriter failed on " << imu_channel;
            return false;
        }
        joined += " + " + imu_channel;
    }

    WriteFn fanout =
        [cloud_writers = std::move(cloud_writers),
         imu_writer = std::move(imu_writer)](
            const std::shared_ptr<SensorSample>& sample) {
            if (!sample) {
                return;
            }
            if (auto* cloud = dynamic_cast<CloudSample*>(sample.get())) {
                const auto msg =
                    std::shared_ptr<CloudMessage>(sample, &cloud->msg);
                for (const auto& writer : cloud_writers) {
                    writer->Write(msg);
                }
                return;
            }
            if (imu_writer != nullptr) {
                if (auto* imu = dynamic_cast<ImuSample*>(sample.get())) {
                    imu_writer->Write(
                        std::shared_ptr<ImuMessage>(sample, &imu->msg));
                }
            }
        };

    RegisterWriter(sensor.id, SensorType::kLidar3d, std::move(fanout));
    AINFO << "writer " << sensor.id << " -> " << joined;
    return true;
}

bool Publisher::OpenRadarWriters(const Config::Sensor& sensor) {
    using ScanMsg = automsgs::msgs::sensor_msgs::RadarScan;
    using TracksMsg = automsgs::msgs::sensor_msgs::RadarTracks;
    using CloudMsg = automsgs::msgs::sensor_msgs::PointCloud2;

    const std::vector<std::string> channels =
        ResolvePublishChannels(sensor, SensorType::kRadar);
    if (channels.empty()) {
        AERROR << "no publish channel for " << sensor.id;
        return false;
    }
    const std::string& scan_channel = channels.front();

    const bool publish_tracks =
        hardware::ParseBool(sensor.params, "publish_tracks", true);
    const bool publish_points =
        hardware::ParseBool(sensor.params, "publish_points", true);
    std::string tracks_channel = hardware::GetString(
        sensor.params, "tracks_channel",
        publish_tracks ? RadarTracksChannelForScan(scan_channel) : "");
    std::string points_channel = hardware::GetString(
        sensor.params, "points_channel",
        publish_points ? RadarPointsChannelForScan(scan_channel) : "");

    auto scan_writer = node_->CreateWriter<ScanMsg>(WriterAttr(scan_channel));
    if (!scan_writer) {
        AERROR << "CreateWriter failed on " << scan_channel;
        return false;
    }

    std::shared_ptr<autolink::Writer<TracksMsg>> tracks_writer;
    if (publish_tracks && !tracks_channel.empty()) {
        tracks_writer =
            node_->CreateWriter<TracksMsg>(WriterAttr(tracks_channel));
        if (!tracks_writer) {
            AERROR << "CreateWriter failed on " << tracks_channel;
            return false;
        }
    }

    std::shared_ptr<autolink::Writer<CloudMsg>> points_writer;
    if (publish_points && !points_channel.empty()) {
        points_writer =
            node_->CreateWriter<CloudMsg>(WriterAttr(points_channel));
        if (!points_writer) {
            AERROR << "CreateWriter failed on " << points_channel;
            return false;
        }
    }

    // Extra scan fanout when YAML lists multiple channels.
    std::vector<std::shared_ptr<autolink::Writer<ScanMsg>>> extra_scan;
    for (std::size_t i = 1; i < channels.size(); ++i) {
        auto w = node_->CreateWriter<ScanMsg>(WriterAttr(channels[i]));
        if (!w) {
            AERROR << "CreateWriter failed on " << channels[i];
            return false;
        }
        extra_scan.push_back(std::move(w));
    }

    std::string joined = scan_channel;
    if (tracks_writer) {
        joined += " + " + tracks_channel;
    }
    if (points_writer) {
        joined += " + " + points_channel;
    }

    WriteFn fanout =
        [scan_writer = std::move(scan_writer),
         tracks_writer = std::move(tracks_writer),
         points_writer = std::move(points_writer),
         extra_scan = std::move(extra_scan)](
            const std::shared_ptr<SensorSample>& sample) {
            if (!sample) {
                return;
            }
            auto* frame = dynamic_cast<RadarSample*>(sample.get());
            if (frame == nullptr) {
                return;
            }
            const auto scan =
                std::shared_ptr<ScanMsg>(sample, &frame->msg);
            scan_writer->Write(scan);
            for (const auto& w : extra_scan) {
                w->Write(scan);
            }
            if (tracks_writer && frame->has_tracks) {
                tracks_writer->Write(
                    std::shared_ptr<TracksMsg>(sample, &frame->tracks));
            }
            if (points_writer && frame->has_cloud) {
                points_writer->Write(
                    std::shared_ptr<CloudMsg>(sample, &frame->cloud));
            }
        };

    RegisterWriter(sensor.id, SensorType::kRadar, std::move(fanout));
    AINFO << "writer " << sensor.id << " -> " << joined;
    return true;
}

template <SensorType kType>
bool Publisher::OpenTypedWriter(const Config::Sensor& sensor) {
    using Traits = SensorTraits<kType>;
    using Sample = typename Traits::Sample;
    using Message = typename Traits::Message;
    const std::vector<std::string> channels =
        ResolvePublishChannels(sensor, kType);
    if (channels.empty()) {
        AERROR << "no publish channel for " << sensor.id;
        return false;
    }

    std::vector<WriteFn> writers;
    writers.reserve(channels.size());
    std::string joined;
    for (const std::string& channel : channels) {
        auto writer = node_->CreateWriter<Message>(WriterAttr(channel));
        if (!writer) {
            AERROR << "CreateWriter failed on " << channel;
            return false;
        }
        writers.push_back(
            [writer](const std::shared_ptr<SensorSample>& sample) {
                if (!sample) {
                    return;
                }
                // Skip non-matching polymorphic samples (e.g. LidarPacketScan
                // on a PointCloud2 writer).
                auto* data = dynamic_cast<Sample*>(sample.get());
                if (data == nullptr) {
                    return;
                }
                writer->Write(std::shared_ptr<Message>(sample, &data->msg));
            });
        if (!joined.empty()) {
            joined += ", ";
        }
        joined += channel;
    }

    WriteFn fanout = [writers = std::move(writers)](
                         const std::shared_ptr<SensorSample>& sample) {
        for (const WriteFn& write : writers) {
            write(sample);
        }
    };
    RegisterWriter(sensor.id, kType, std::move(fanout));
    AINFO << "writer " << sensor.id << " -> " << joined;
    return true;
}

}  // namespace bridge
}  // namespace autodriver
