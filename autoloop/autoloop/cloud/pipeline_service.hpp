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
 * @file pipeline_service.hpp
 * @brief Runnable L2-L6 Cloud Pipeline Daemon: HTTP PUT/GET + Validate + PrivacyGate +
 *        Dedup + Multi-modal LeRobot Convert + SQLite WAL Metadata + AutoLabel + TraceIndex.
 */

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_set>
#include <vector>

#include "cloud/conversion/mcap_to_lerobot/converter.hpp"
#include "cloud/datasets/regression_set/regression_set.hpp"
#include "cloud/diagnostics/trace_index/trace_index.hpp"
#include "cloud/governance/auto_label/auto_labeler.hpp"
#include "cloud/governance/auto_label/hard_example_miner.hpp"
#include "cloud/governance/human_review/review_queue.hpp"
#include "cloud/governance/metadata_store/metadata_store.hpp"
#include "cloud/ingestion/dedup/dedup.hpp"
#include "cloud/ingestion/record_receiver/object_store.hpp"
#include "cloud/ingestion/record_receiver/record_receiver.hpp"
#include "cloud/publishing/model_publisher/http_model_server.hpp"
#include "common/base/status.hpp"
#include "common/proto/autoloop_conf.pb.h"

namespace autoloop {
namespace cloud {

struct CloudPipelineStats {
    uint64_t ingested_ok{0};
    uint64_t duplicates_skipped{0};
    uint64_t rejected{0};
};

class CloudPipelineService {
public:
    CloudPipelineService() = default;
    ~CloudPipelineService();

    /// Configure all L2/L3/L5/L6 cloud subsystems from CloudPipelineOptions proto.
    common::Status Init(const common::CloudPipelineOptions& opts,
                        const ConvertOptions& conv_opts = {});

    /// Configure number of concurrent L2 conversion worker threads (default: 4).
    void SetConversionWorkers(size_t workers);
    size_t conversion_workers() const { return conversion_workers_; }

    /// Start HTTP server (OTA model GET + episode PUT/PATCH/HEAD) and background ingest scanner.
    common::Status Start();

    /// Start HTTPS/mTLS server and background ingest scanner.
    common::Status StartTls(const std::string& cert_pem_path,
                            const std::string& key_pem_path,
                            const std::string& client_ca_pem_path = "");

    /// Gracefully stop scanner thread and HTTP server, flushing persistent indexes.
    void Stop();

    /// Run full L2->L3->L6 intake on a single episode dir or .mcap path (thread-safe).
    common::Status ProcessEpisode(const std::string& episode_path);

    /// Process a batch of episodes concurrently across the L2 conversion worker pool.
    size_t ProcessEpisodesParallel(const std::vector<std::string>& episode_paths);

    /// Scan ingest_dir once for complete uploaded episodes and process them in parallel.
    size_t ScanIngestOnce();

    uint16_t bound_port() const { return http_server_.bound_port(); }
    bool running() const { return running_.load(std::memory_order_acquire); }
    bool tls_enabled() const { return http_server_.tls_enabled(); }
    bool mtls_enabled() const { return http_server_.mtls_enabled(); }
    CloudPipelineStats stats() const;
    const MetadataStore& metadata_store() const { return metadata_; }
    const TraceIndex& trace_index() const { return trace_index_; }
    const ReviewQueue& review_queue() const { return review_queue_; }
    const RegressionSet& regression_set() const { return regression_set_; }
    bool s3_archive_enabled() const { return s3_enabled_; }

private:
    void ConfigureMetrics();
    void ConfigureWebRoutes();
    common::Status SaveRegressionScene(const RegressionScene& scene) const;
    void ScanLoop();

    common::CloudPipelineOptions opts_;
    ConvertOptions conv_opts_;
    std::string lerobot_root_;
    std::string regression_set_path_;
    std::unique_ptr<RecordReceiver> receiver_;
    std::unique_ptr<IObjectStore> object_store_;
    bool s3_enabled_{false};
    Dedup dedup_;
    Converter converter_;
    MetadataStore metadata_;
    AutoLabeler labeler_;
    HardExampleMiner miner_;
    ReviewQueue review_queue_;
    RegressionSet regression_set_;
    TraceIndex trace_index_;
    HttpModelServer http_server_;

    size_t conversion_workers_{4};
    mutable std::mutex mu_;
    std::unordered_set<std::string> attempted_dirs_;
    std::unordered_set<std::string> in_flight_ids_;
    CloudPipelineStats stats_{};
    std::atomic<bool> running_{false};
    std::thread scanner_thread_;
    bool initialized_{false};
};

}  // namespace cloud
}  // namespace autoloop
