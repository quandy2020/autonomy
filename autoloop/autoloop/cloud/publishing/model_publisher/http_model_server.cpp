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
 * @brief Streaming O(1)-RAM POSIX HTTP/1.1 server: GET (with Range 206) & PUT episode ingest.
 */

#include "cloud/publishing/model_publisher/http_model_server.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>

#include "common/base/hash_util.hpp"
#include "common/base/path_util.hpp"

namespace autoloop {
namespace cloud {
namespace {

constexpr size_t kStreamChunkBytes = 65536;
constexpr size_t kMaxHeaderBytes = 16384;
constexpr uint64_t kMaxUploadBytes = 512ULL * 1024ULL * 1024ULL;  // 512 MB guard.

bool IsSafeSegment(const std::string& s) {
    return !s.empty() && s.find('/') == std::string::npos &&
           s.find('\\') == std::string::npos &&
           s.find("..") == std::string::npos;
}

bool SendAll(int fd, const char* data, size_t len) {
    size_t sent = 0;
    while (sent < len) {
        const ssize_t n = ::send(fd, data + sent, len - sent, MSG_NOSIGNAL);
        if (n <= 0) {
            return false;
        }
        sent += static_cast<size_t>(n);
    }
    return true;
}

void SendResponse(int fd, int code, const char* status,
                  const char* content_type, const std::string& body) {
    std::ostringstream hdr;
    hdr << "HTTP/1.1 " << code << " " << status << "\r\n"
        << "Content-Type: " << content_type << "\r\n"
        << "Content-Length: " << body.size() << "\r\n"
        << "Connection: close\r\n\r\n";
    const std::string h = hdr.str();
    if (SendAll(fd, h.data(), h.size()) && !body.empty()) {
        SendAll(fd, body.data(), body.size());
    }
}

std::string FindHeader(const std::string& headers, const std::string& key_lower) {
    std::istringstream iss(headers);
    std::string line;
    while (std::getline(iss, line)) {
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        const auto colon = line.find(':');
        if (colon == std::string::npos) {
            continue;
        }
        std::string k = line.substr(0, colon);
        std::transform(k.begin(), k.end(), k.begin(), [](unsigned char c) {
            return static_cast<char>(std::tolower(c));
        });
        if (k == key_lower) {
            std::string val = line.substr(colon + 1);
            size_t start = 0;
            while (start < val.size() &&
                   (val[start] == ' ' || val[start] == '\t')) {
                ++start;
            }
            return val.substr(start);
        }
    }
    return {};
}

bool ParseRangeHeader(const std::string& range_hdr, uint64_t file_size,
                      uint64_t* start_out, uint64_t* end_out) {
    const std::string prefix = "bytes=";
    if (range_hdr.rfind(prefix, 0) != 0 || file_size == 0) {
        return false;
    }
    const std::string spec = range_hdr.substr(prefix.size());
    const auto dash = spec.find('-');
    if (dash == std::string::npos) {
        return false;
    }
    try {
        const std::string s_part = spec.substr(0, dash);
        const std::string e_part = spec.substr(dash + 1);
        if (s_part.empty()) {
            return false;
        }
        const uint64_t s = std::stoull(s_part);
        const uint64_t e = e_part.empty() ? (file_size - 1ULL)
                                          : std::min<uint64_t>(
                                                std::stoull(e_part),
                                                file_size - 1ULL);
        if (s > e || s >= file_size) {
            return false;
        }
        *start_out = s;
        *end_out = e;
        return true;
    } catch (...) {
        return false;
    }
}

void StreamFile(int fd, const std::string& path, const char* content_type,
                const std::string& range_hdr) {
    std::error_code ec;
    const uint64_t file_size = std::filesystem::file_size(path, ec);
    if (ec) {
        SendResponse(fd, 404, "Not Found", "text/plain", "missing\n");
        return;
    }
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        SendResponse(fd, 404, "Not Found", "text/plain", "missing\n");
        return;
    }

    uint64_t start = 0;
    uint64_t end = file_size > 0 ? file_size - 1ULL : 0;
    bool partial = false;
    if (!range_hdr.empty()) {
        if (!ParseRangeHeader(range_hdr, file_size, &start, &end)) {
            SendResponse(fd, 416, "Range Not Satisfiable", "text/plain",
                         "invalid range\n");
            return;
        }
        partial = true;
    }

    const uint64_t to_send = file_size == 0 ? 0 : (end - start + 1ULL);
    std::ostringstream hdr;
    if (partial) {
        hdr << "HTTP/1.1 206 Partial Content\r\n"
            << "Content-Range: bytes " << start << "-" << end << "/"
            << file_size << "\r\n";
    } else {
        hdr << "HTTP/1.1 200 OK\r\n";
    }
    hdr << "Accept-Ranges: bytes\r\n"
        << "Content-Type: " << content_type << "\r\n"
        << "Content-Length: " << to_send << "\r\n"
        << "Connection: close\r\n\r\n";
    const std::string h = hdr.str();
    if (!SendAll(fd, h.data(), h.size())) {
        return;
    }
    if (to_send == 0) {
        return;
    }
    if (start > 0) {
        in.seekg(static_cast<std::streamoff>(start), std::ios::beg);
    }
    std::array<char, kStreamChunkBytes> buf{};
    uint64_t remaining = to_send;
    while (remaining > 0 && in) {
        const size_t want = static_cast<size_t>(
            std::min<uint64_t>(remaining, buf.size()));
        in.read(buf.data(), static_cast<std::streamsize>(want));
        const std::streamsize got = in.gcount();
        if (got <= 0) {
            break;
        }
        if (!SendAll(fd, buf.data(), static_cast<size_t>(got))) {
            break;
        }
        remaining -= static_cast<uint64_t>(got);
    }
}

}  // namespace

HttpModelServer::~HttpModelServer() { Stop(); }

common::Status HttpModelServer::Start(const std::string& publish_root,
                                      const std::string& bind_host,
                                      uint16_t port,
                                      const std::string& ingest_root) {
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
    if (::listen(fd, 32) != 0) {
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
    ingest_root_ = ingest_root;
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
            timeval tv{};
            tv.tv_sec = 5;
            tv.tv_usec = 0;
            ::setsockopt(cfd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
            ::setsockopt(cfd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
            HandleClient(cfd);
            ::close(cfd);
        }
    }
}

void HttpModelServer::HandleClient(int client_fd) const {
    std::string raw;
    raw.reserve(2048);
    std::array<char, 4096> buf{};
    size_t hdr_end = std::string::npos;
    while (raw.size() < kMaxHeaderBytes) {
        const ssize_t n = ::recv(client_fd, buf.data(), buf.size(), 0);
        if (n <= 0) {
            return;
        }
        raw.append(buf.data(), static_cast<size_t>(n));
        hdr_end = raw.find("\r\n\r\n");
        if (hdr_end != std::string::npos) {
            break;
        }
    }
    if (hdr_end == std::string::npos) {
        SendResponse(client_fd, 431, "Request Header Fields Too Large",
                     "text/plain", "headers too large\n");
        return;
    }
    const std::string header_block = raw.substr(0, hdr_end);
    const size_t body_offset = hdr_end + 4U;

    const auto first_nl = header_block.find("\r\n");
    const std::string req_line =
        first_nl == std::string::npos ? header_block
                                      : header_block.substr(0, first_nl);
    const std::string rest_headers =
        first_nl == std::string::npos ? std::string{}
                                      : header_block.substr(first_nl + 2U);

    std::istringstream iss(req_line);
    std::string method;
    std::string uri;
    iss >> method >> uri;

    if (method == "GET") {
        HandleGet(client_fd, uri, rest_headers);
    } else if (method == "PUT") {
        HandlePut(client_fd, uri, rest_headers, raw.data() + body_offset,
                  raw.size() - body_offset);
    } else {
        SendResponse(client_fd, 405, "Method Not Allowed", "text/plain",
                     "method not allowed\n");
    }
}

void HttpModelServer::HandleGet(int client_fd, const std::string& uri,
                                const std::string& headers) const {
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
    const char* ctype = file == "manifest.json" ? "application/json"
                                                : "application/octet-stream";
    StreamFile(client_fd, full, ctype, FindHeader(headers, "range"));
}

void HttpModelServer::HandlePut(int client_fd, const std::string& uri,
                                const std::string& headers,
                                const char* body_prefix,
                                size_t body_prefix_len) const {
    if (ingest_root_.empty()) {
        SendResponse(client_fd, 403, "Forbidden", "text/plain",
                     "ingest disabled\n");
        return;
    }
    const std::string prefix = "/episodes/";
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
    const std::string ep_id = rest.substr(0, slash);
    const std::string file = rest.substr(slash + 1);
    if (!IsSafeSegment(ep_id) || !IsSafeSegment(file)) {
        SendResponse(client_fd, 403, "Forbidden", "text/plain", "forbidden\n");
        return;
    }
    const std::string cl_str = FindHeader(headers, "content-length");
    if (cl_str.empty()) {
        SendResponse(client_fd, 411, "Length Required", "text/plain",
                     "missing content-length\n");
        return;
    }
    uint64_t content_len = 0;
    try {
        content_len = std::stoull(cl_str);
    } catch (...) {
        SendResponse(client_fd, 400, "Bad Request", "text/plain",
                     "bad content-length\n");
        return;
    }
    if (content_len > kMaxUploadBytes) {
        SendResponse(client_fd, 413, "Payload Too Large", "text/plain",
                     "payload too large\n");
        return;
    }

    const std::string ep_dir = common::JoinPath(ingest_root_, ep_id);
    if (!common::EnsureDirectory(ep_dir)) {
        SendResponse(client_fd, 500, "Internal Server Error", "text/plain",
                     "mkdir failed\n");
        return;
    }
    const std::string dst = common::JoinPath(ep_dir, file);
    const std::string tmp = dst + ".tmp";
    std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
    if (!out) {
        SendResponse(client_fd, 500, "Internal Server Error", "text/plain",
                     "open tmp failed\n");
        return;
    }

    common::Sha256Hasher hasher;
    uint64_t received = 0;
    if (body_prefix_len > 0) {
        const size_t take = static_cast<size_t>(
            std::min<uint64_t>(content_len, body_prefix_len));
        out.write(body_prefix, static_cast<std::streamsize>(take));
        hasher.Update(reinterpret_cast<const uint8_t*>(body_prefix), take);
        received += take;
    }
    std::array<char, kStreamChunkBytes> buf{};
    while (received < content_len) {
        const size_t want = static_cast<size_t>(
            std::min<uint64_t>(content_len - received, buf.size()));
        const ssize_t n = ::recv(client_fd, buf.data(), want, 0);
        if (n <= 0) {
            out.close();
            std::error_code ec;
            std::filesystem::remove(tmp, ec);
            SendResponse(client_fd, 400, "Bad Request", "text/plain",
                         "truncated body\n");
            return;
        }
        out.write(buf.data(), n);
        hasher.Update(reinterpret_cast<const uint8_t*>(buf.data()),
                      static_cast<size_t>(n));
        received += static_cast<uint64_t>(n);
    }
    out.flush();
    const bool ok_io = static_cast<bool>(out);
    out.close();
    if (!ok_io) {
        std::error_code ec;
        std::filesystem::remove(tmp, ec);
        SendResponse(client_fd, 500, "Internal Server Error", "text/plain",
                     "write failed\n");
        return;
    }

    const std::string actual_sha = hasher.FinalizeHex();
    const std::string expected_sha = FindHeader(headers, "x-content-sha256");
    if (!expected_sha.empty()) {
        std::string exp_lower = expected_sha;
        std::transform(exp_lower.begin(), exp_lower.end(), exp_lower.begin(),
                       [](unsigned char c) {
                           return static_cast<char>(std::tolower(c));
                       });
        if (!common::ConstantTimeEquals(actual_sha, exp_lower)) {
            std::error_code ec;
            std::filesystem::remove(tmp, ec);
            SendResponse(client_fd, 400, "Bad Request", "text/plain",
                         "sha256 mismatch\n");
            return;
        }
    }

    std::error_code ec;
    std::filesystem::rename(tmp, dst, ec);
    if (ec) {
        std::filesystem::remove(tmp, ec);
        SendResponse(client_fd, 500, "Internal Server Error", "text/plain",
                     "rename failed\n");
        return;
    }
    SendResponse(client_fd, 200, "OK", "application/json",
                 "{\"status\":\"stored\",\"sha256\":\"" + actual_sha + "\"}\n");
}

}  // namespace cloud
}  // namespace autoloop
