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

/**
 * @file data_agent_component.cpp
 * @brief Bypass capture loop with optional async disk flush worker. Never publishes /cmd_vel.
 */

#include "robot/data_agent/data_agent_component.hpp"

#include "common/base/path_util.hpp"
#include "common/base/rt_thread.hpp"

namespace autoloop {
namespace robot {

DataAgentComponent::DataAgentComponent(std::string record_root,
                                       std::string robot_id)
    : robot_id_(std::move(robot_id)),
      ring_(2'000'000'000, 64ULL * 1024ULL * 1024ULL),
      writer_({record_root, robot_id_}),
      uploader_(common::JoinPath(record_root, "staging")) {
    tel_.SetRobotId(robot_id_);
    triggers_.AddRule(
        TriggerRule(TriggerKind::kTakeover, Priority::kP0, kSampleTeleop));
    triggers_.AddRule(
        TriggerRule(TriggerKind::kTaskFail, Priority::kP0, kSampleFeedback));
    triggers_.AddRule(TriggerRule(TriggerKind::kEstop, Priority::kP0, 0));
}

DataAgentComponent::DataAgentComponent(const common::DataAgentOptions& opts)
    : robot_id_(opts.robot_id().empty() ? "robot_01" : opts.robot_id()),
      ring_(opts.ring_window_sec() > 0.0
                ? static_cast<int64_t>(opts.ring_window_sec() * 1e9)
                : 2'000'000'000LL,
            opts.ring_max_bytes() > 0 ? static_cast<size_t>(opts.ring_max_bytes())
                                      : 64ULL * 1024ULL * 1024ULL),
      writer_({opts.record_root().empty() ? "/tmp/autoloop/records"
                                          : opts.record_root(),
               robot_id_}),
      uploader_(opts.upload_dest().empty()
                    ? common::JoinPath(opts.record_root().empty()
                                           ? "/tmp/autoloop/records"
                                           : opts.record_root(),
                                       "staging")
                    : opts.upload_dest()),
      worker_cpu_core_(opts.worker_cpu_core()) {
    tel_.SetRobotId(robot_id_);
    triggers_.AddRule(
        TriggerRule(TriggerKind::kTakeover, Priority::kP0, kSampleTeleop));
    triggers_.AddRule(
        TriggerRule(TriggerKind::kTaskFail, Priority::kP0, kSampleFeedback));
    triggers_.AddRule(TriggerRule(TriggerKind::kEstop, Priority::kP0, 0));
    if (opts.async_flush()) {
        StartAsync(opts.max_pending_flushes() > 0 ? opts.max_pending_flushes()
                                                  : 16U);
    }
}

DataAgentComponent::~DataAgentComponent() { StopAsync(); }

void DataAgentComponent::StartAsync(size_t max_pending_flushes) {
    std::lock_guard<std::mutex> lock(async_mu_);
    if (async_running_) {
        return;
    }
    max_pending_flushes_ = max_pending_flushes == 0 ? 1 : max_pending_flushes;
    async_running_ = true;
    async_worker_ = std::thread(&DataAgentComponent::AsyncWorkerLoop, this);
}

void DataAgentComponent::DrainAsync() {
    std::unique_lock<std::mutex> lock(async_mu_);
    drain_cv_.wait(lock, [this]() {
        return async_queue_.empty() && async_inflight_ == 0;
    });
}

void DataAgentComponent::StopAsync() {
    {
        std::lock_guard<std::mutex> lock(async_mu_);
        if (!async_running_) {
            return;
        }
        async_running_ = false;
    }
    async_cv_.notify_all();
    if (async_worker_.joinable()) {
        async_worker_.join();
    }
}

void DataAgentComponent::AsyncWorkerLoop() {
    if (worker_cpu_core_ >= 0) {
        (void)common::PinCurrentThreadToCore(worker_cpu_core_);
    }
    while (true) {
        FlushJob job;
        {
            std::unique_lock<std::mutex> lock(async_mu_);
            async_cv_.wait(lock, [this]() {
                return !async_running_ || !async_queue_.empty();
            });
            if (async_queue_.empty()) {
                if (!async_running_) {
                    return;
                }
                continue;
            }
            job = std::move(async_queue_.front());
            async_queue_.pop_front();
            ++async_inflight_;
        }
        (void)ExecuteFlush(job.samples, job.event);
        {
            std::lock_guard<std::mutex> lock(async_mu_);
            --async_inflight_;
        }
        drain_cv_.notify_all();
    }
}

common::Status DataAgentComponent::OnSample(Sample sample) {
    auto events = triggers_.Observe(sample);
    const auto camp_matches =
        campaigns_.Evaluate(sample, sample.clock.utc_ns());
    for (const auto& m : camp_matches) {
        events.push_back(m.event);
    }
    ring_.Push(std::move(sample));
    tel_.SetRingSamples(ring_.size());
    const uint64_t dropped = ring_.dropped_count();
    if (dropped > last_ring_dropped_) {
        tel_.AddDropped(dropped - last_ring_dropped_);
        last_ring_dropped_ = dropped;
    }
    for (const auto& ev : events) {
        auto st = Flush(ev);
        if (!st.ok()) {
            return st;
        }
    }
    return common::Status::OK();
}

common::Status DataAgentComponent::ManualSnapshot(const std::string& reason) {
    return Flush(triggers_.Manual(reason));
}

common::Status DataAgentComponent::PumpUpload() {
    std::lock_guard<std::mutex> lock(io_mu_);
    auto st = uploader_.PumpOnce();
    tel_.SetUploadPending(uploader_.pending());
    return st;
}

common::Status DataAgentComponent::Flush(const TriggerEvent& ev) {
    auto snapshot = ring_.Snapshot();
    {
        std::lock_guard<std::mutex> lock(async_mu_);
        if (async_running_) {
            if (async_queue_.size() >= max_pending_flushes_) {
                async_dropped_.fetch_add(1U, std::memory_order_relaxed);
                tel_.AddDropped(1U);
                return common::Status::OK();  // Non-blocking backpressure.
            }
            async_queue_.push_back({std::move(snapshot), ev});
            async_cv_.notify_one();
            return common::Status::OK();
        }
    }
    return ExecuteFlush(snapshot, ev);
}

common::Status DataAgentComponent::ExecuteFlush(
    const std::vector<Sample>& samples, const TriggerEvent& ev) {
    std::lock_guard<std::mutex> lock(io_mu_);
    std::string dir;
    const auto& ver = version_.check();
    auto st = writer_.Write(samples, ev, ver, &dir);
    if (!st.ok()) {
        tel_.SetError(st.message());
        return st;
    }
    tel_.SetSnapshots(writer_.snapshots_written());
    if (ver.admitted) {
        uploader_.Enqueue({dir, ev.priority, 0});
    }
    tel_.SetUploadPending(uploader_.pending());
    return common::Status::OK();
}

}  // namespace robot
}  // namespace autoloop
