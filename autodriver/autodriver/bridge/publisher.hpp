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
 * @file publisher.hpp
 * @brief Autolink bridge that publishes sensor samples to configured channels.
 */

#ifndef AUTODRIVER_BRIDGE_PUBLISHER_HPP_
#define AUTODRIVER_BRIDGE_PUBLISHER_HPP_

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>

#include "autodriver/sample_sink.hpp"
#include "autolink/base/atomic_rw_lock.hpp"
#include "autolink/node/node.hpp"
#include "autolink/node/writer.hpp"
#include <automsgs/msgs/diagnostic_msgs/diagnostic_array.pb.h>
#include "autolink/common/macros.hpp"

namespace autodriver {
namespace bridge {

/**
 * @class autodriver::bridge::Publisher
 * @brief Owns (or borrows) an Autolink Node and Writers; core autodriver never
 *        calls Write().
 *
 * HandleSensorSample routes each sensor into its own bounded per-sensor FIFO
 * inside one of two dedicated publish lanes:
 *   - Lane 0 (low-latency): IMU, GPS, 2D Lidar, Radar, Range, Odom, Mic
 *   - Lane 1 (high-bandwidth): Camera, 3D Lidar
 *
 * This prevents heavy Image / PointCloud2 serialization from head-of-line
 * blocking real-time IMU/Radar samples, and prevents any bursty sensor from
 * evicting another sensor's queued samples. Drops are counted per sensor.
 */
class Publisher : public SampleSink {
public:
  /**
   * @brief SharedPtr / ConstSharedPtr aliases and Class::make_shared().
   */
  AUTOLINK_SHARED_PTR_DEFINITIONS(Publisher)

  /**
   * @brief Disable copy construction and copy assignment.
   */
  DISALLOW_COPY_AND_ASSIGN(Publisher)

    /**
     * @brief Creates an internal Autolink node on Initialize().
     * @param[in] node_name Autolink node name.
     * @param[in] async_queue_capacity Per-sensor queue bound (min 1).
     */
    explicit Publisher(std::string node_name = "autodriver",
                       std::size_t async_queue_capacity = 64);

    /**
     * @brief Borrows an existing Autolink node (e.g. from autolink::Component<>).
     * @param[in] external_node Pre-created Autolink node (must be non-null).
     * @param[in] async_queue_capacity Per-sensor queue bound (min 1).
     */
    explicit Publisher(std::shared_ptr<autolink::Node> external_node,
                       std::size_t async_queue_capacity = 64);

    /**
     * @brief Tears down publish threads, writers, and releases the Autolink node.
     */
    ~Publisher() override;

    /**
     * @brief Creates the Autolink node (if not borrowed) and starts publish lanes.
     * @return true when the node exists or was created successfully.
     */
    bool Initialize();

    /**
     * @brief Access the underlying Autolink node.
     * @return Raw pointer to the node, or nullptr before Initialize().
     */
    autolink::Node* GetNode() { return node_.get(); }

    /**
     * @brief Opens protobuf writers for a newly attached sensor.
     * @param[in] sensor Sensor configuration used to create output channels.
     * @param[in] type Sensor modality selecting the writer message type.
     * @return true when writers were opened successfully; false on failure.
     */
    bool HandleSensorAttach(const Config::Sensor& sensor, SensorType type) override;

    /**
     * @brief Removes writers and drops queued samples when a sensor detaches.
     * @param[in] id Sensor identifier whose writers should be closed.
     */
    void HandleSensorDetach(const SensorId& id) override;

    /**
     * @brief Enqueues a sample into the sensor's lane for asynchronous Write.
     * @param[in] sample Shared sample to publish; ignored when null.
     */
    void HandleSensorSample(std::shared_ptr<SensorSample> sample) override;

    /**
     * @brief Publishes DiagnosticArray on /diagnostics (created lazily).
     * @param[in] snapshot Device health payload to convert and publish.
     */
    void HandleDiagnostic(const diagnostics::DiagnosticSnapshot& snapshot) override;

    /**
     * @brief Optional override for the diagnostics channel (default /diagnostics).
     * @param[in] channel Autolink channel name for DiagnosticArray.
     */
    void SetDiagnosticsChannel(std::string channel);

    /**
     * @brief Number of samples dropped for a specific sensor due to queue overflow.
     */
    std::uint64_t DroppedCount(const SensorId& id) const;

    /**
     * @brief Total samples dropped across all sensors due to queue overflow.
     */
    std::uint64_t TotalDroppedCount() const {
        return total_dropped_.load(std::memory_order_relaxed);
    }

private:
    enum LaneIndex : std::size_t {
        kLowLatencyLane = 0,
        kHighBandwidthLane = 1,
        kLaneCount = 2,
    };

    // Callable that serializes and writes one sample type.
    using WriteFn = std::function<void(const std::shared_ptr<SensorSample>&)>;

    struct WriterEntry {
        WriteFn write;
        LaneIndex lane{kLowLatencyLane};
    };

    struct PendingSample {
        WriteFn write;
        std::shared_ptr<SensorSample> sample;
    };

    struct SensorSlot {
        std::deque<PendingSample> queue;
        bool in_ready_list{false};
        std::uint64_t dropped_count{0};
    };

    struct PublishLane {
        mutable std::mutex mutex;
        std::condition_variable cv;
        std::unordered_map<SensorId, SensorSlot> slots;
        std::deque<SensorId> ready_ids;
        std::atomic<bool> running{false};
        std::thread worker;
    };

    static LaneIndex LaneForSensorType(SensorType type);

    template <SensorType kType>
    bool OpenTypedWriter(const Config::Sensor& sensor);

    bool OpenCameraWriters(const Config::Sensor& sensor);
    bool OpenLidar3dWriters(const Config::Sensor& sensor);
    bool OpenRadarWriters(const Config::Sensor& sensor);

    void RegisterWriter(const SensorId& id, SensorType type, WriteFn fanout);
    void EnsurePublishThreads();
    void StopPublishThreads();
    void PublishLoop(std::size_t lane_idx);

    // Autolink node name passed at construction.
    std::string node_name_;

    // Shared Autolink node owning (or borrowing) all writers.
    std::shared_ptr<autolink::Node> node_{nullptr};

    // Per-sensor write dispatch table keyed by SensorId.
    std::unordered_map<SensorId, WriterEntry> writers_;

    // Autolink diagnostics writer (lazy).
    std::shared_ptr<
        autolink::Writer<automsgs::msgs::diagnostic_msgs::DiagnosticArray>>
        diagnostics_writer_{nullptr};
    std::string diagnostics_channel_ = "/diagnostics";

    // Protects writers_ and diagnostics_writer_ during attach/detach/lookup.
    mutable autolink::base::AtomicRWLock lock_;

    // Per-sensor bounded queue capacity in each lane.
    std::size_t async_capacity_;
    std::array<PublishLane, kLaneCount> lanes_;
    std::atomic<std::uint64_t> total_dropped_{0};
};

}  // namespace bridge
}  // namespace autodriver

#endif  // AUTODRIVER_BRIDGE_PUBLISHER_HPP_
