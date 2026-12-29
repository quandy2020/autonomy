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
 * @brief Lightweight POSIX HTTP/1.1 server serving published models to robot ModelSync.
 */

#include <atomic>
#include <cstdint>
#include <string>
#include <thread>

#include "common/base/status.hpp"

namespace autoloop {
namespace cloud {

class HttpModelServer {
public:
    HttpModelServer() = default;
    ~HttpModelServer();

    /**
     * @brief Start HTTP server serving publish_root on bind_host:port (port 0 = ephemeral).
     */
    common::Status Start(const std::string& publish_root,
                         const std::string& bind_host = "127.0.0.1",
                         uint16_t port = 0);

    void Stop();
    uint16_t bound_port() const { return bound_port_; }
    bool running() const { return running_.load(std::memory_order_acquire); }

private:
    void ServeLoop();
    void HandleClient(int client_fd) const;

    std::string publish_root_;
    int listen_fd_{-1};
    uint16_t bound_port_{0};
    std::atomic<bool> running_{false};
    std::thread thread_;
};

}  // namespace cloud
}  // namespace autoloop
