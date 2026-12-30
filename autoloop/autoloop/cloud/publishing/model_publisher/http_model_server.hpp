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
 * @file http_model_server.hpp
 * @brief Multi-threaded streaming HTTP/HTTPS server for OTA (Range 206),
 *        episode PUT ingest, dynamic Trigger Campaign serving, and Prometheus /metrics.
 */

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "common/base/status.hpp"

namespace autoloop {
namespace cloud {

struct HttpCustomResponse {
    int status_code{200};
    std::string status_text{"OK"};
    std::string content_type{"application/json"};
    std::string body;
};

class HttpModelServer {
public:
    using ExtraMetricsFn = std::function<std::string()>;
    /// Optional custom route handler for GET/POST endpoints (e.g., L3 /review Web UI & REST API).
    /// Return true if handled, false to fall through to default routes.
    using CustomRouteFn = std::function<bool(
        const std::string& method, const std::string& uri,
        const std::string& body, HttpCustomResponse* response)>;

    HttpModelServer() = default;
    ~HttpModelServer();

    /**
     * @brief Start plain HTTP/1.1 server with bounded worker pool.
     */
    common::Status Start(const std::string& publish_root,
                         const std::string& bind_host = "127.0.0.1",
                         uint16_t port = 0,
                         const std::string& ingest_root = "",
                         size_t worker_threads = 4);

    /**
     * @brief Start OpenSSL TLS/HTTPS (or mTLS) server using PEM certificate & private key.
     *
     * When @p client_ca_pem_path is non-empty, Mutual TLS (mTLS) is enforced:
     * every client MUST present a valid X.509 certificate signed by the CA.
     */
    common::Status StartTls(const std::string& publish_root,
                            const std::string& cert_pem_path,
                            const std::string& key_pem_path,
                            const std::string& bind_host = "127.0.0.1",
                            uint16_t port = 0,
                            const std::string& ingest_root = "",
                            size_t worker_threads = 4,
                            const std::string& client_ca_pem_path = "");

    /// Register optional callback appending extra Prometheus metrics lines to /metrics.
    void SetExtraMetricsCallback(ExtraMetricsFn fn);

    /// Register optional custom GET/POST handler (e.g. L3 Human Review Web UI & API).
    void SetCustomRouteHandler(CustomRouteFn fn);

    void Stop();
    uint16_t bound_port() const { return bound_port_; }
    bool running() const { return running_.load(std::memory_order_acquire); }
    bool tls_enabled() const { return ssl_ctx_ != nullptr; }
    bool mtls_enabled() const { return mtls_enabled_; }
    uint64_t mtls_handshakes_total() const {
        return mtls_handshakes_total_.load(std::memory_order_relaxed);
    }
    uint64_t mtls_rejected_total() const {
        return mtls_rejected_total_.load(std::memory_order_relaxed);
    }
    static bool TlsAvailable();

private:
    common::Status StartImpl(const std::string& publish_root,
                             const std::string& bind_host, uint16_t port,
                             const std::string& ingest_root,
                             size_t worker_threads, void* ssl_ctx,
                             bool mtls_enabled);
    void AcceptLoop();
    void WorkerLoop();
    void HandleClient(int client_fd) const;
    std::string RenderMetrics() const;

    std::string publish_root_;
    std::string ingest_root_;
    int listen_fd_{-1};
    uint16_t bound_port_{0};
    void* ssl_ctx_{nullptr};  ///< Owned SSL_CTX* when TLS is enabled.
    bool mtls_enabled_{false};
    std::atomic<bool> running_{false};
    std::thread accept_thread_;

    std::mutex q_mu_;
    std::condition_variable q_cv_;
    std::deque<int> client_queue_;
    std::vector<std::thread> workers_;

    mutable std::mutex metrics_cb_mu_;
    ExtraMetricsFn extra_metrics_cb_;
    CustomRouteFn custom_route_cb_;

    mutable std::atomic<uint64_t> req_total_{0};
    mutable std::atomic<uint64_t> get_models_total_{0};
    mutable std::atomic<uint64_t> put_episodes_total_{0};
    mutable std::atomic<uint64_t> patch_chunks_total_{0};
    mutable std::atomic<uint64_t> mtls_handshakes_total_{0};
    mutable std::atomic<uint64_t> mtls_rejected_total_{0};
    mutable std::atomic<uint64_t> errors_total_{0};
    mutable std::atomic<uint64_t> bytes_sent_total_{0};
    mutable std::atomic<uint64_t> bytes_recv_total_{0};
};

}  // namespace cloud
}  // namespace autoloop
