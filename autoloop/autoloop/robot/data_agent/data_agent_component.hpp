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

#pragma once

/**
 * @file data_agent_component.hpp
 * @brief L1 bypass capture loop (sync or non-blocking async flush). Never publishes /cmd_vel.
 */

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "common/base/status.hpp"
#include "common/proto/autoloop_conf.pb.h"
#include "robot/data_agent/ring_buffer/ring_buffer.hpp"
#include "robot/data_agent/safety_guard/safety_guard.hpp"
#include "robot/data_agent/snapshot_writer/snapshot_writer.hpp"
#include "robot/data_agent/telemetry/telemetry_collector.hpp"
#include "robot/data_agent/trigger_manager/trigger_campaign.hpp"
#include "robot/data_agent/trigger_manager/trigger_manager.hpp"
#include "robot/data_agent/uploader/uploader.hpp"
#include "robot/data_agent/version_stamp/version_stamp.hpp"

namespace autoloop {
namespace robot {

class DataAgentComponent {
public:
    DataAgentComponent(std::string record_root, std::string robot_id);
    explicit DataAgentComponent(const common::DataAgentOptions& opts);
    ~DataAgentComponent();

    /// Start background flush worker so OnSample never blocks on disk I/O.
    void StartAsync(size_t max_pending_flushes = 16);

    /// Wait until all queued async flushes have completed.
    void DrainAsync();

    /// Stop background flush worker cleanly (drains pending work).
    void StopAsync();

    common::Status OnSample(Sample sample);
    common::Status ManualSnapshot(const std::string& reason);
    common::Status PumpUpload();

    SafetyGuard& safety() { return safety_; }
    TriggerCampaignManager& campaigns() { return campaigns_; }
    const TelemetryCollector& telemetry() const { return tel_; }
    uint64_t async_dropped_flushes() const {
        return async_dropped_.load(std::memory_order_relaxed);
    }

private:
    struct FlushJob {
        std::vector<Sample> samples;
        TriggerEvent event;
    };

    common::Status Flush(const TriggerEvent& ev);
    common::Status ExecuteFlush(const std::vector<Sample>& samples,
                                const TriggerEvent& ev);
    void AsyncWorkerLoop();

    std::string robot_id_;
    RingBuffer ring_;
    TriggerManager triggers_;
    TriggerCampaignManager campaigns_;
    SnapshotWriter writer_;
    Uploader uploader_;
    VersionStamp version_;
    SafetyGuard safety_;
    TelemetryCollector tel_;
    uint64_t last_ring_dropped_{0};
    int32_t worker_cpu_core_{-1};

    std::mutex io_mu_;
    std::mutex async_mu_;
    std::condition_variable async_cv_;
    std::condition_variable drain_cv_;
    std::deque<FlushJob> async_queue_;
    size_t max_pending_flushes_{16};
    bool async_running_{false};
    size_t async_inflight_{0};
    std::atomic<uint64_t> async_dropped_{0};
    std::thread async_worker_;
};

}  // namespace robot
}  // namespace autoloop
