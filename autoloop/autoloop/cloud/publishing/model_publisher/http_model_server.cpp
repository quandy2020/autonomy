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
 * @file http_model_server.cpp
 * @brief Lightweight POSIX HTTP/1.1 server serving published models to robot ModelSync.
 */

#include "cloud/publishing/model_publisher/http_model_server.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstring>
#include <sstream>

#include "common/base/path_util.hpp"

namespace autoloop {
namespace cloud {
namespace {

bool IsSafeSegment(const std::string& s) {
    return !s.empty() && s.find('/') == std::string::npos &&
           s.find('\\') == std::string::npos &&
           s.find("..") == std::string::npos;
}

void SendAll(int fd, const char* data, size_t len) {
    size_t sent = 0;
    while (sent < len) {
        const ssize_t n = ::send(fd, data + sent, len - sent, MSG_NOSIGNAL);
        if (n <= 0) {
            break;
        }
        sent += static_cast<size_t>(n);
    }
}

void SendResponse(int fd, int code, const char* status, const char* content_type,
                  const std::string& body) {
    std::ostringstream hdr;
    hdr << "HTTP/1.1 " << code << " " << status << "\r\n"
        << "Content-Type: " << content_type << "\r\n"
        << "Content-Length: " << body.size() << "\r\n"
        << "Connection: close\r\n\r\n";
    const std::string h = hdr.str();
    SendAll(fd, h.data(), h.size());
    if (!body.empty()) {
        SendAll(fd, body.data(), body.size());
    }
}

}  // namespace

HttpModelServer::~HttpModelServer() { Stop(); }

common::Status HttpModelServer::Start(const std::string& publish_root,
                                      const std::string& bind_host,
                                      uint16_t port) {
    Stop();
    if (publish_root.empty()) {
        return common::Status::Error("empty publish_root");
    }
    int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        return common::Status::Error("socket failed");
    }
    int opt = 1;
    ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    if (::inet_pton(AF_INET, bind_host.c_str(), &addr.sin_addr) != 1) {
        ::close(fd);
        return common::Status::Error("invalid bind_host");
    }
    if (::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        ::close(fd);
        return common::Status::Error("bind failed");
    }
    if (::listen(fd, 16) != 0) {
        ::close(fd);
        return common::Status::Error("listen failed");
    }
    sockaddr_in actual{};
    socklen_t alen = sizeof(actual);
    if (::getsockname(fd, reinterpret_cast<sockaddr*>(&actual), &alen) != 0) {
        ::close(fd);
        return common::Status::Error("getsockname failed");
    }
    publish_root_ = publish_root;
    listen_fd_ = fd;
    bound_port_ = ntohs(actual.sin_port);
    running_.store(true, std::memory_order_release);
    thread_ = std::thread(&HttpModelServer::ServeLoop, this);
    return common::Status::OK();
}

void HttpModelServer::Stop() {
    running_.store(false, std::memory_order_release);
    if (thread_.joinable()) {
        thread_.join();
    }
    if (listen_fd_ >= 0) {
        ::close(listen_fd_);
        listen_fd_ = -1;
    }
    bound_port_ = 0;
}

void HttpModelServer::ServeLoop() {
    while (running_.load(std::memory_order_acquire)) {
        pollfd pfd{};
        pfd.fd = listen_fd_;
        pfd.events = POLLIN;
        const int rc = ::poll(&pfd, 1, 50);
        if (rc <= 0 || (pfd.revents & POLLIN) == 0) {
            continue;
        }
        int cfd = ::accept(listen_fd_, nullptr, nullptr);
        if (cfd >= 0) {
            HandleClient(cfd);
            ::close(cfd);
        }
    }
}

void HttpModelServer::HandleClient(int client_fd) const {
    char buf[2048];
    const ssize_t n = ::recv(client_fd, buf, sizeof(buf) - 1, 0);
    if (n <= 0) {
        return;
    }
    buf[n] = '\0';
    std::istringstream iss(buf);
    std::string method;
    std::string uri;
    iss >> method >> uri;
    if (method != "GET") {
        SendResponse(client_fd, 405, "Method Not Allowed", "text/plain",
                     "method not allowed\n");
        return;
    }
    if (uri == "/healthz") {
        SendResponse(client_fd, 200, "OK", "application/json",
                     "{\"status\":\"ok\"}\n");
        return;
    }
    const std::string prefix = "/models/";
    if (uri.rfind(prefix, 0) != 0) {
        SendResponse(client_fd, 404, "Not Found", "text/plain", "not found\n");
        return;
    }
    const std::string rest = uri.substr(prefix.size());
    const auto slash = rest.find('/');
    if (slash == std::string::npos) {
        SendResponse(client_fd, 400, "Bad Request", "text/plain", "bad uri\n");
        return;
    }
    const std::string version = rest.substr(0, slash);
    const std::string file = rest.substr(slash + 1);
    if (!IsSafeSegment(version) ||
        (file != "model.bin" && file != "manifest.json")) {
        SendResponse(client_fd, 403, "Forbidden", "text/plain", "forbidden\n");
        return;
    }
    const std::string full =
        common::JoinPath(common::JoinPath(publish_root_, version), file);
    std::string content;
    if (!common::ReadFile(full, &content)) {
        SendResponse(client_fd, 404, "Not Found", "text/plain", "missing\n");
        return;
    }
    const char* ctype = file == "manifest.json" ? "application/json"
                                                : "application/octet-stream";
    SendResponse(client_fd, 200, "OK", ctype, content);
}

}  // namespace cloud
}  // namespace autoloop
