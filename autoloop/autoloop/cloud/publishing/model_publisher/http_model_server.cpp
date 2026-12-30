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
 * @brief Multi-threaded streaming HTTP/HTTPS server (OpenSSL TLS, Range 206,
 *        PUT episode ingest, dynamic campaigns, and Prometheus /metrics).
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

#ifdef AUTOLOOP_WITH_OPENSSL
#include <openssl/ssl.h>
#include <openssl/x509.h>
#endif

#include "common/base/hash_util.hpp"
#include "common/base/path_util.hpp"

namespace autoloop {
namespace cloud {
namespace {

constexpr size_t kStreamChunkBytes = 65536;
constexpr size_t kMaxHeaderBytes = 16384;
constexpr size_t kMaxQueuedClients = 128;
constexpr uint64_t kMaxUploadBytes = 512ULL * 1024ULL * 1024ULL;

bool IsSafeSegment(const std::string& s) {
    return !s.empty() && s.find('/') == std::string::npos &&
           s.find('\\') == std::string::npos &&
           s.find("..") == std::string::npos;
}

class ConnIo {
public:
    ConnIo(int fd, void* ssl_ctx, bool require_client_cert) : fd_(fd) {
#ifdef AUTOLOOP_WITH_OPENSSL
        if (ssl_ctx != nullptr) {
            ssl_ = SSL_new(static_cast<SSL_CTX*>(ssl_ctx));
            if (ssl_ != nullptr) {
                SSL_set_fd(ssl_, fd_);
                if (SSL_accept(ssl_) <= 0) {
                    SSL_free(ssl_);
                    ssl_ = nullptr;
                    handshake_ok_ = false;
                } else if (require_client_cert) {
                    X509* cert = SSL_get_peer_certificate(ssl_);
                    if (cert == nullptr ||
                        SSL_get_verify_result(ssl_) != X509_V_OK) {
                        if (cert != nullptr) X509_free(cert);
                        SSL_shutdown(ssl_);
                        SSL_free(ssl_);
                        ssl_ = nullptr;
                        handshake_ok_ = false;
                    } else {
                        char cn_buf[256] = {};
                        X509_NAME* subj = X509_get_subject_name(cert);
                        if (subj != nullptr) {
                            const int n = X509_NAME_get_text_by_NID(
                                subj, NID_commonName, cn_buf, sizeof(cn_buf));
                            if (n > 0) {
                                peer_cn_.assign(cn_buf, static_cast<size_t>(n));
                            }
                        }
                        X509_free(cert);
                    }
                }
            } else {
                handshake_ok_ = false;
            }
        }
#else
        (void)ssl_ctx;
        (void)require_client_cert;
#endif
    }

    ~ConnIo() {
#ifdef AUTOLOOP_WITH_OPENSSL
        if (ssl_ != nullptr) {
            SSL_shutdown(ssl_);
            SSL_free(ssl_);
            ssl_ = nullptr;
        }
#endif
    }

    bool ok() const { return handshake_ok_; }
    const std::string& peer_cn() const { return peer_cn_; }

    ssize_t Read(char* buf, size_t len) const {
#ifdef AUTOLOOP_WITH_OPENSSL
        if (ssl_ != nullptr) {
            return SSL_read(ssl_, buf, static_cast<int>(len));
        }
#endif
        return ::recv(fd_, buf, len, 0);
    }

    bool WriteAll(const char* data, size_t len,
                  std::atomic<uint64_t>* bytes_sent) const {
        size_t sent = 0;
        while (sent < len) {
            ssize_t n = 0;
#ifdef AUTOLOOP_WITH_OPENSSL
            if (ssl_ != nullptr) {
                n = SSL_write(ssl_, data + sent,
                              static_cast<int>(len - sent));
            } else {
                n = ::send(fd_, data + sent, len - sent, MSG_NOSIGNAL);
            }
#else
            n = ::send(fd_, data + sent, len - sent, MSG_NOSIGNAL);
#endif
            if (n <= 0) {
                return false;
            }
            sent += static_cast<size_t>(n);
        }
        if (bytes_sent != nullptr) {
            bytes_sent->fetch_add(len, std::memory_order_relaxed);
        }
        return true;
    }

private:
    int fd_{-1};
#ifdef AUTOLOOP_WITH_OPENSSL
    SSL* ssl_{nullptr};
#endif
    bool handshake_ok_{true};
    std::string peer_cn_;
};

void SendResponseWithHeaders(const ConnIo& io, int code, const char* status,
                             const char* content_type,
                             const std::string& extra_headers,
                             const std::string& body, bool head_only,
                             std::atomic<uint64_t>* bytes_sent,
                             std::atomic<uint64_t>* errors_total) {
    if (code >= 400 && errors_total != nullptr) {
        errors_total->fetch_add(1U, std::memory_order_relaxed);
    }
    std::ostringstream hdr;
    hdr << "HTTP/1.1 " << code << " " << status << "\r\n"
        << "Content-Type: " << content_type << "\r\n"
        << "Content-Length: " << body.size() << "\r\n"
        << extra_headers
        << "Connection: close\r\n\r\n";
    const std::string h = hdr.str();
    if (io.WriteAll(h.data(), h.size(), bytes_sent) && !head_only &&
        !body.empty()) {
        io.WriteAll(body.data(), body.size(), bytes_sent);
    }
}

void SendResponse(const ConnIo& io, int code, const char* status,
                  const char* content_type, const std::string& body,
                  std::atomic<uint64_t>* bytes_sent,
                  std::atomic<uint64_t>* errors_total) {
    SendResponseWithHeaders(io, code, status, content_type, "", body, false,
                            bytes_sent, errors_total);
}

std::string FindHeader(const std::string& headers,
                       const std::string& key_lower) {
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
        const uint64_t e = e_part.empty()
                               ? (file_size - 1ULL)
                               : std::min<uint64_t>(std::stoull(e_part),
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

void StreamFile(const ConnIo& io, const std::string& path,
                const char* content_type, const std::string& range_hdr,
                std::atomic<uint64_t>* bytes_sent,
                std::atomic<uint64_t>* errors_total) {
    std::error_code ec;
    const uint64_t file_size = std::filesystem::file_size(path, ec);
    if (ec) {
        SendResponse(io, 404, "Not Found", "text/plain", "missing\n",
                     bytes_sent, errors_total);
        return;
    }
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        SendResponse(io, 404, "Not Found", "text/plain", "missing\n",
                     bytes_sent, errors_total);
        return;
    }

    uint64_t start = 0;
    uint64_t end = file_size > 0 ? file_size - 1ULL : 0;
    bool partial = false;
    if (!range_hdr.empty()) {
        if (!ParseRangeHeader(range_hdr, file_size, &start, &end)) {
            SendResponse(io, 416, "Range Not Satisfiable", "text/plain",
                         "invalid range\n", bytes_sent, errors_total);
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
    if (!io.WriteAll(h.data(), h.size(), bytes_sent) || to_send == 0) {
        return;
    }
    if (start > 0) {
        in.seekg(static_cast<std::streamoff>(start), std::ios::beg);
    }
    std::array<char, kStreamChunkBytes> buf{};
    uint64_t remaining = to_send;
    while (remaining > 0 && in) {
        const size_t want =
            static_cast<size_t>(std::min<uint64_t>(remaining, buf.size()));
        in.read(buf.data(), static_cast<std::streamsize>(want));
        const std::streamsize got = in.gcount();
        if (got <= 0) {
            break;
        }
        if (!io.WriteAll(buf.data(), static_cast<size_t>(got), bytes_sent)) {
            break;
        }
        remaining -= static_cast<uint64_t>(got);
    }
}

}  // namespace

bool HttpModelServer::TlsAvailable() {
#ifdef AUTOLOOP_WITH_OPENSSL
    return true;
#else
    return false;
#endif
}

HttpModelServer::~HttpModelServer() { Stop(); }

void HttpModelServer::SetExtraMetricsCallback(ExtraMetricsFn fn) {
    std::lock_guard<std::mutex> lock(metrics_cb_mu_);
    extra_metrics_cb_ = std::move(fn);
}

void HttpModelServer::SetCustomRouteHandler(CustomRouteFn fn) {
    std::lock_guard<std::mutex> lock(metrics_cb_mu_);
    custom_route_cb_ = std::move(fn);
}

common::Status HttpModelServer::Start(const std::string& publish_root,
                                      const std::string& bind_host,
                                      uint16_t port,
                                      const std::string& ingest_root,
                                      size_t worker_threads) {
    return StartImpl(publish_root, bind_host, port, ingest_root, worker_threads,
                     nullptr, false);
}

common::Status HttpModelServer::StartTls(
    const std::string& publish_root, const std::string& cert_pem_path,
    const std::string& key_pem_path, const std::string& bind_host,
    uint16_t port, const std::string& ingest_root, size_t worker_threads,
    const std::string& client_ca_pem_path) {
#ifndef AUTOLOOP_WITH_OPENSSL
    (void)publish_root;
    (void)cert_pem_path;
    (void)key_pem_path;
    (void)bind_host;
    (void)port;
    (void)ingest_root;
    (void)worker_threads;
    (void)client_ca_pem_path;
    return common::Status::Error("built without OpenSSL TLS");
#else
    SSL_CTX* ctx = SSL_CTX_new(TLS_server_method());
    if (ctx == nullptr) {
        return common::Status::Error("SSL_CTX_new failed");
    }
    SSL_CTX_set_min_proto_version(ctx, TLS1_2_VERSION);
    if (SSL_CTX_use_certificate_file(ctx, cert_pem_path.c_str(),
                                     SSL_FILETYPE_PEM) != 1 ||
        SSL_CTX_use_PrivateKey_file(ctx, key_pem_path.c_str(),
                                    SSL_FILETYPE_PEM) != 1 ||
        SSL_CTX_check_private_key(ctx) != 1) {
        SSL_CTX_free(ctx);
        return common::Status::Error("invalid TLS cert or key PEM");
    }
    bool mtls = false;
    if (!client_ca_pem_path.empty()) {
        if (SSL_CTX_load_verify_locations(ctx, client_ca_pem_path.c_str(),
                                          nullptr) != 1) {
            SSL_CTX_free(ctx);
            return common::Status::Error("invalid client CA PEM");
        }
        SSL_CTX_set_verify(
            ctx, SSL_VERIFY_PEER | SSL_VERIFY_FAIL_IF_NO_PEER_CERT, nullptr);
        SSL_CTX_set_verify_depth(ctx, 4);
        mtls = true;
    }
    auto st = StartImpl(publish_root, bind_host, port, ingest_root,
                        worker_threads, ctx, mtls);
    if (!st.ok()) {
        SSL_CTX_free(ctx);
    }
    return st;
#endif
}

common::Status HttpModelServer::StartImpl(const std::string& publish_root,
                                          const std::string& bind_host,
                                          uint16_t port,
                                          const std::string& ingest_root,
                                          size_t worker_threads,
                                          void* ssl_ctx, bool mtls_enabled) {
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
    if (::listen(fd, 64) != 0) {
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
    ssl_ctx_ = ssl_ctx;
    mtls_enabled_ = mtls_enabled;
    running_.store(true, std::memory_order_release);

    const size_t n_workers = std::max<size_t>(1U, worker_threads);
    workers_.reserve(n_workers);
    for (size_t i = 0; i < n_workers; ++i) {
        workers_.emplace_back(&HttpModelServer::WorkerLoop, this);
    }
    accept_thread_ = std::thread(&HttpModelServer::AcceptLoop, this);
    return common::Status::OK();
}

void HttpModelServer::Stop() {
    running_.store(false, std::memory_order_release);
    if (accept_thread_.joinable()) {
        accept_thread_.join();
    }
    q_cv_.notify_all();
    for (auto& w : workers_) {
        if (w.joinable()) {
            w.join();
        }
    }
    workers_.clear();
    {
        std::lock_guard<std::mutex> lock(q_mu_);
        while (!client_queue_.empty()) {
            ::close(client_queue_.front());
            client_queue_.pop_front();
        }
    }
    if (listen_fd_ >= 0) {
        ::close(listen_fd_);
        listen_fd_ = -1;
    }
#ifdef AUTOLOOP_WITH_OPENSSL
    if (ssl_ctx_ != nullptr) {
        SSL_CTX_free(static_cast<SSL_CTX*>(ssl_ctx_));
        ssl_ctx_ = nullptr;
    }
#endif
    mtls_enabled_ = false;
    bound_port_ = 0;
}

void HttpModelServer::AcceptLoop() {
    while (running_.load(std::memory_order_acquire)) {
        pollfd pfd{};
        pfd.fd = listen_fd_;
        pfd.events = POLLIN;
        const int rc = ::poll(&pfd, 1, 50);
        if (rc <= 0 || (pfd.revents & POLLIN) == 0) {
            continue;
        }
        int cfd = ::accept(listen_fd_, nullptr, nullptr);
        if (cfd < 0) {
            continue;
        }
        timeval tv{};
        tv.tv_sec = 5;
        tv.tv_usec = 0;
        ::setsockopt(cfd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        ::setsockopt(cfd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

        {
            std::lock_guard<std::mutex> lock(q_mu_);
            if (client_queue_.size() >= kMaxQueuedClients) {
                ::close(cfd);
                errors_total_.fetch_add(1U, std::memory_order_relaxed);
                continue;
            }
            client_queue_.push_back(cfd);
        }
        q_cv_.notify_one();
    }
}

void HttpModelServer::WorkerLoop() {
    while (true) {
        int cfd = -1;
        {
            std::unique_lock<std::mutex> lock(q_mu_);
            q_cv_.wait(lock, [this]() {
                return !running_.load(std::memory_order_acquire) ||
                       !client_queue_.empty();
            });
            if (client_queue_.empty()) {
                if (!running_.load(std::memory_order_acquire)) {
                    return;
                }
                continue;
            }
            cfd = client_queue_.front();
            client_queue_.pop_front();
        }
        HandleClient(cfd);
        ::close(cfd);
    }
}

std::string HttpModelServer::RenderMetrics() const {
    std::ostringstream oss;
    oss << "# TYPE autoloop_http_requests_total counter\n"
        << "autoloop_http_requests_total "
        << req_total_.load(std::memory_order_relaxed) << "\n"
        << "# TYPE autoloop_http_get_models_total counter\n"
        << "autoloop_http_get_models_total "
        << get_models_total_.load(std::memory_order_relaxed) << "\n"
        << "# TYPE autoloop_http_put_episodes_total counter\n"
        << "autoloop_http_put_episodes_total "
        << put_episodes_total_.load(std::memory_order_relaxed) << "\n"
        << "# TYPE autoloop_http_patch_chunks_total counter\n"
        << "autoloop_http_patch_chunks_total "
        << patch_chunks_total_.load(std::memory_order_relaxed) << "\n"
        << "# TYPE autoloop_http_mtls_handshakes_total counter\n"
        << "autoloop_http_mtls_handshakes_total "
        << mtls_handshakes_total_.load(std::memory_order_relaxed) << "\n"
        << "# TYPE autoloop_http_mtls_rejected_total counter\n"
        << "autoloop_http_mtls_rejected_total "
        << mtls_rejected_total_.load(std::memory_order_relaxed) << "\n"
        << "# TYPE autoloop_http_errors_total counter\n"
        << "autoloop_http_errors_total "
        << errors_total_.load(std::memory_order_relaxed) << "\n"
        << "# TYPE autoloop_http_bytes_sent_total counter\n"
        << "autoloop_http_bytes_sent_total "
        << bytes_sent_total_.load(std::memory_order_relaxed) << "\n"
        << "# TYPE autoloop_http_bytes_received_total counter\n"
        << "autoloop_http_bytes_received_total "
        << bytes_recv_total_.load(std::memory_order_relaxed) << "\n";
    ExtraMetricsFn cb;
    {
        std::lock_guard<std::mutex> lock(metrics_cb_mu_);
        cb = extra_metrics_cb_;
    }
    if (cb) {
        oss << cb();
    }
    return oss.str();
}

void HttpModelServer::HandleClient(int client_fd) const {
    ConnIo io(client_fd, ssl_ctx_, mtls_enabled_);
    if (!io.ok()) {
        if (mtls_enabled_) {
            mtls_rejected_total_.fetch_add(1U, std::memory_order_relaxed);
        }
        errors_total_.fetch_add(1U, std::memory_order_relaxed);
        return;
    }
    if (mtls_enabled_) {
        mtls_handshakes_total_.fetch_add(1U, std::memory_order_relaxed);
    }

    std::string raw;
    raw.reserve(2048);
    std::array<char, 4096> buf{};
    size_t hdr_end = std::string::npos;
    while (raw.size() < kMaxHeaderBytes) {
        const ssize_t n = io.Read(buf.data(), buf.size());
        if (n <= 0) {
            return;
        }
        bytes_recv_total_.fetch_add(static_cast<uint64_t>(n),
                                    std::memory_order_relaxed);
        raw.append(buf.data(), static_cast<size_t>(n));
        hdr_end = raw.find("\r\n\r\n");
        if (hdr_end != std::string::npos) {
            break;
        }
    }
    if (hdr_end == std::string::npos) {
        SendResponse(io, 431, "Request Header Fields Too Large", "text/plain",
                     "headers too large\n", &bytes_sent_total_, &errors_total_);
        return;
    }
    req_total_.fetch_add(1U, std::memory_order_relaxed);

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

    // Dispatch custom GET/POST routes (e.g., L3 Human Review Workbench & REST API).
    if (method == "GET" || method == "POST") {
        CustomRouteFn route_cb;
        {
            std::lock_guard<std::mutex> lock(metrics_cb_mu_);
            route_cb = custom_route_cb_;
        }
        if (route_cb) {
            std::string req_body;
            if (method == "POST") {
                const std::string cl_str =
                    FindHeader(rest_headers, "content-length");
                uint64_t content_len = 0;
                if (!cl_str.empty()) {
                    try {
                        content_len = std::stoull(cl_str);
                    } catch (...) {
                        SendResponse(io, 400, "Bad Request", "text/plain",
                                     "bad content-length\n", &bytes_sent_total_,
                                     &errors_total_);
                        return;
                    }
                }
                constexpr uint64_t kMaxApiBody = 1024ULL * 1024ULL;
                if (content_len > kMaxApiBody) {
                    SendResponse(io, 413, "Payload Too Large", "text/plain",
                                 "body too large\n", &bytes_sent_total_,
                                 &errors_total_);
                    return;
                }
                req_body.reserve(static_cast<size_t>(content_len));
                const size_t pref = raw.size() - body_offset;
                if (pref > 0) {
                    const size_t take = static_cast<size_t>(
                        std::min<uint64_t>(content_len, pref));
                    req_body.append(raw.data() + body_offset, take);
                }
                std::array<char, 4096> bbuf{};
                while (req_body.size() < content_len) {
                    const size_t want = static_cast<size_t>(std::min<uint64_t>(
                        content_len - req_body.size(), bbuf.size()));
                    const ssize_t n = io.Read(bbuf.data(), want);
                    if (n <= 0) break;
                    bytes_recv_total_.fetch_add(static_cast<uint64_t>(n),
                                                std::memory_order_relaxed);
                    req_body.append(bbuf.data(), static_cast<size_t>(n));
                }
            }
            HttpCustomResponse resp;
            if (route_cb(method, uri, req_body, &resp)) {
                SendResponse(io, resp.status_code, resp.status_text.c_str(),
                             resp.content_type.c_str(), resp.body,
                             &bytes_sent_total_, &errors_total_);
                return;
            }
        }
    }

    if (method == "GET") {
        if (uri == "/healthz") {
            SendResponse(io, 200, "OK", "application/json",
                         "{\"status\":\"ok\"}\n", &bytes_sent_total_,
                         &errors_total_);
            return;
        }
        if (uri == "/metrics") {
            SendResponse(io, 200, "OK", "text/plain; version=0.0.4",
                         RenderMetrics(), &bytes_sent_total_, &errors_total_);
            return;
        }
        if (uri == "/campaigns/latest") {
            const std::string camp_path =
                common::JoinPath(publish_root_, "campaigns/latest.json");
            std::string body;
            if (!common::ReadFile(camp_path, &body)) {
                SendResponse(io, 200, "OK", "application/json",
                             "{\"campaigns\":[]}\n", &bytes_sent_total_,
                             &errors_total_);
                return;
            }
            SendResponse(io, 200, "OK", "application/json", body,
                         &bytes_sent_total_, &errors_total_);
            return;
        }
        const std::string prefix = "/models/";
        if (uri.rfind(prefix, 0) != 0) {
            SendResponse(io, 404, "Not Found", "text/plain", "not found\n",
                         &bytes_sent_total_, &errors_total_);
            return;
        }
        const std::string rest = uri.substr(prefix.size());
        const auto slash = rest.find('/');
        if (slash == std::string::npos) {
            SendResponse(io, 400, "Bad Request", "text/plain", "bad uri\n",
                         &bytes_sent_total_, &errors_total_);
            return;
        }
        const std::string version = rest.substr(0, slash);
        const std::string file = rest.substr(slash + 1);
        if (!IsSafeSegment(version) ||
            (file != "model.bin" && file != "manifest.json")) {
            SendResponse(io, 403, "Forbidden", "text/plain", "forbidden\n",
                         &bytes_sent_total_, &errors_total_);
            return;
        }
        get_models_total_.fetch_add(1U, std::memory_order_relaxed);
        const std::string full =
            common::JoinPath(common::JoinPath(publish_root_, version), file);
        const char* ctype = file == "manifest.json"
                                ? "application/json"
                                : "application/octet-stream";
        StreamFile(io, full, ctype, FindHeader(rest_headers, "range"),
                   &bytes_sent_total_, &errors_total_);
        return;
    }

    if (method == "PUT") {
        if (ingest_root_.empty()) {
            SendResponse(io, 403, "Forbidden", "text/plain",
                         "ingest disabled\n", &bytes_sent_total_,
                         &errors_total_);
            return;
        }
        const std::string prefix = "/episodes/";
        if (uri.rfind(prefix, 0) != 0) {
            SendResponse(io, 404, "Not Found", "text/plain", "not found\n",
                         &bytes_sent_total_, &errors_total_);
            return;
        }
        const std::string rest = uri.substr(prefix.size());
        const auto slash = rest.find('/');
        if (slash == std::string::npos) {
            SendResponse(io, 400, "Bad Request", "text/plain", "bad uri\n",
                         &bytes_sent_total_, &errors_total_);
            return;
        }
        const std::string ep_id = rest.substr(0, slash);
        const std::string file = rest.substr(slash + 1);
        if (!IsSafeSegment(ep_id) || !IsSafeSegment(file)) {
            SendResponse(io, 403, "Forbidden", "text/plain", "forbidden\n",
                         &bytes_sent_total_, &errors_total_);
            return;
        }
        const std::string cl_str = FindHeader(rest_headers, "content-length");
        if (cl_str.empty()) {
            SendResponse(io, 411, "Length Required", "text/plain",
                         "missing content-length\n", &bytes_sent_total_,
                         &errors_total_);
            return;
        }
        uint64_t content_len = 0;
        try {
            content_len = std::stoull(cl_str);
        } catch (...) {
            SendResponse(io, 400, "Bad Request", "text/plain",
                         "bad content-length\n", &bytes_sent_total_,
                         &errors_total_);
            return;
        }
        if (content_len > kMaxUploadBytes) {
            SendResponse(io, 413, "Payload Too Large", "text/plain",
                         "payload too large\n", &bytes_sent_total_,
                         &errors_total_);
            return;
        }

        const std::string ep_dir = common::JoinPath(ingest_root_, ep_id);
        if (!common::EnsureDirectory(ep_dir)) {
            SendResponse(io, 500, "Internal Server Error", "text/plain",
                         "mkdir failed\n", &bytes_sent_total_, &errors_total_);
            return;
        }
        const std::string dst = common::JoinPath(ep_dir, file);
        const std::string tmp = dst + ".tmp";
        std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
        if (!out) {
            SendResponse(io, 500, "Internal Server Error", "text/plain",
                         "open tmp failed\n", &bytes_sent_total_,
                         &errors_total_);
            return;
        }

        common::Sha256Hasher hasher;
        uint64_t received = 0;
        const size_t body_prefix_len = raw.size() - body_offset;
        if (body_prefix_len > 0) {
            const size_t take = static_cast<size_t>(
                std::min<uint64_t>(content_len, body_prefix_len));
            out.write(raw.data() + body_offset,
                      static_cast<std::streamsize>(take));
            hasher.Update(
                reinterpret_cast<const uint8_t*>(raw.data() + body_offset),
                take);
            received += take;
        }
        std::array<char, kStreamChunkBytes> chunk{};
        while (received < content_len) {
            const size_t want = static_cast<size_t>(
                std::min<uint64_t>(content_len - received, chunk.size()));
            const ssize_t n = io.Read(chunk.data(), want);
            if (n <= 0) {
                out.close();
                std::error_code ec;
                std::filesystem::remove(tmp, ec);
                SendResponse(io, 400, "Bad Request", "text/plain",
                             "truncated body\n", &bytes_sent_total_,
                             &errors_total_);
                return;
            }
            bytes_recv_total_.fetch_add(static_cast<uint64_t>(n),
                                        std::memory_order_relaxed);
            out.write(chunk.data(), n);
            hasher.Update(reinterpret_cast<const uint8_t*>(chunk.data()),
                          static_cast<size_t>(n));
            received += static_cast<uint64_t>(n);
        }
        out.flush();
        const bool ok_io = static_cast<bool>(out);
        out.close();
        if (!ok_io) {
            std::error_code ec;
            std::filesystem::remove(tmp, ec);
            SendResponse(io, 500, "Internal Server Error", "text/plain",
                         "write failed\n", &bytes_sent_total_, &errors_total_);
            return;
        }

        const std::string actual_sha = hasher.FinalizeHex();
        const std::string expected_sha =
            FindHeader(rest_headers, "x-content-sha256");
        if (!expected_sha.empty()) {
            std::string exp_lower = expected_sha;
            std::transform(exp_lower.begin(), exp_lower.end(),
                           exp_lower.begin(), [](unsigned char c) {
                               return static_cast<char>(std::tolower(c));
                           });
            if (!common::ConstantTimeEquals(actual_sha, exp_lower)) {
                std::error_code ec;
                std::filesystem::remove(tmp, ec);
                SendResponse(io, 400, "Bad Request", "text/plain",
                             "sha256 mismatch\n", &bytes_sent_total_,
                             &errors_total_);
                return;
            }
        }

        std::error_code ec;
        std::filesystem::rename(tmp, dst, ec);
        if (ec) {
            std::filesystem::remove(tmp, ec);
            SendResponse(io, 500, "Internal Server Error", "text/plain",
                         "rename failed\n", &bytes_sent_total_, &errors_total_);
            return;
        }
        put_episodes_total_.fetch_add(1U, std::memory_order_relaxed);
        SendResponse(io, 200, "OK", "application/json",
                     "{\"status\":\"stored\",\"sha256\":\"" + actual_sha +
                         "\"}\n",
                     &bytes_sent_total_, &errors_total_);
        return;
    }

    if (method == "HEAD") {
        if (ingest_root_.empty()) {
            SendResponseWithHeaders(io, 403, "Forbidden", "text/plain", "", "",
                                    true, &bytes_sent_total_, &errors_total_);
            return;
        }
        const std::string prefix = "/episodes/";
        if (uri.rfind(prefix, 0) != 0) {
            SendResponseWithHeaders(io, 404, "Not Found", "text/plain", "", "",
                                    true, &bytes_sent_total_, &errors_total_);
            return;
        }
        const std::string rest = uri.substr(prefix.size());
        const auto slash = rest.find('/');
        if (slash == std::string::npos) {
            SendResponseWithHeaders(io, 400, "Bad Request", "text/plain", "",
                                    "", true, &bytes_sent_total_,
                                    &errors_total_);
            return;
        }
        const std::string ep_id = rest.substr(0, slash);
        const std::string file = rest.substr(slash + 1);
        if (!IsSafeSegment(ep_id) || !IsSafeSegment(file)) {
            SendResponseWithHeaders(io, 403, "Forbidden", "text/plain", "", "",
                                    true, &bytes_sent_total_, &errors_total_);
            return;
        }
        const std::string ep_dir = common::JoinPath(ingest_root_, ep_id);
        const std::string dst = common::JoinPath(ep_dir, file);
        const std::string part = dst + ".part";
        std::error_code ec;
        if (std::filesystem::is_regular_file(dst, ec)) {
            const uint64_t sz = std::filesystem::file_size(dst, ec);
            std::string sha;
            (void)common::Sha256File(dst, &sha);
            std::ostringstream xh;
            xh << "X-Upload-Offset: " << sz << "\r\n"
               << "X-Upload-Complete: 1\r\n"
               << "X-Content-SHA256: " << sha << "\r\n";
            SendResponseWithHeaders(io, 200, "OK", "application/octet-stream",
                                    xh.str(), "", true, &bytes_sent_total_,
                                    &errors_total_);
            return;
        }
        if (std::filesystem::is_regular_file(part, ec)) {
            const uint64_t sz = std::filesystem::file_size(part, ec);
            std::ostringstream xh;
            xh << "X-Upload-Offset: " << sz << "\r\n"
               << "X-Upload-Complete: 0\r\n";
            SendResponseWithHeaders(io, 200, "OK", "application/octet-stream",
                                    xh.str(), "", true, &bytes_sent_total_,
                                    &errors_total_);
            return;
        }
        SendResponseWithHeaders(
            io, 404, "Not Found", "text/plain",
            "X-Upload-Offset: 0\r\nX-Upload-Complete: 0\r\n", "", true,
            &bytes_sent_total_, &errors_total_);
        return;
    }

    if (method == "PATCH") {
        if (ingest_root_.empty()) {
            SendResponse(io, 403, "Forbidden", "text/plain",
                         "ingest disabled\n", &bytes_sent_total_,
                         &errors_total_);
            return;
        }
        const std::string prefix = "/episodes/";
        if (uri.rfind(prefix, 0) != 0) {
            SendResponse(io, 404, "Not Found", "text/plain", "not found\n",
                         &bytes_sent_total_, &errors_total_);
            return;
        }
        const std::string rest = uri.substr(prefix.size());
        const auto slash = rest.find('/');
        if (slash == std::string::npos) {
            SendResponse(io, 400, "Bad Request", "text/plain", "bad uri\n",
                         &bytes_sent_total_, &errors_total_);
            return;
        }
        const std::string ep_id = rest.substr(0, slash);
        const std::string file = rest.substr(slash + 1);
        if (!IsSafeSegment(ep_id) || !IsSafeSegment(file)) {
            SendResponse(io, 403, "Forbidden", "text/plain", "forbidden\n",
                         &bytes_sent_total_, &errors_total_);
            return;
        }
        const std::string cl_str = FindHeader(rest_headers, "content-length");
        const std::string off_str = FindHeader(rest_headers, "x-upload-offset");
        if (cl_str.empty() || off_str.empty()) {
            SendResponse(io, 400, "Bad Request", "text/plain",
                         "missing content-length or x-upload-offset\n",
                         &bytes_sent_total_, &errors_total_);
            return;
        }
        uint64_t content_len = 0;
        uint64_t req_offset = 0;
        try {
            content_len = std::stoull(cl_str);
            req_offset = std::stoull(off_str);
        } catch (...) {
            SendResponse(io, 400, "Bad Request", "text/plain",
                         "invalid offset or length\n", &bytes_sent_total_,
                         &errors_total_);
            return;
        }
        if (req_offset + content_len > kMaxUploadBytes) {
            SendResponse(io, 413, "Payload Too Large", "text/plain",
                         "payload too large\n", &bytes_sent_total_,
                         &errors_total_);
            return;
        }
        const std::string ep_dir = common::JoinPath(ingest_root_, ep_id);
        if (!common::EnsureDirectory(ep_dir)) {
            SendResponse(io, 500, "Internal Server Error", "text/plain",
                         "mkdir failed\n", &bytes_sent_total_, &errors_total_);
            return;
        }
        const std::string dst = common::JoinPath(ep_dir, file);
        const std::string part = dst + ".part";
        std::error_code ec;
        uint64_t current_size = 0;
        if (std::filesystem::is_regular_file(part, ec)) {
            current_size = std::filesystem::file_size(part, ec);
        }
        if (req_offset != current_size) {
            std::ostringstream xh;
            xh << "X-Upload-Offset: " << current_size << "\r\n";
            SendResponseWithHeaders(io, 409, "Conflict", "text/plain",
                                    xh.str(), "offset mismatch\n", false,
                                    &bytes_sent_total_, &errors_total_);
            return;
        }

        const auto mode =
            req_offset == 0 ? (std::ios::binary | std::ios::trunc)
                            : (std::ios::binary | std::ios::app);
        std::ofstream out(part, mode);
        if (!out) {
            SendResponse(io, 500, "Internal Server Error", "text/plain",
                         "open part failed\n", &bytes_sent_total_,
                         &errors_total_);
            return;
        }
        uint64_t received = 0;
        const size_t body_prefix_len = raw.size() - body_offset;
        if (body_prefix_len > 0) {
            const size_t take = static_cast<size_t>(
                std::min<uint64_t>(content_len, body_prefix_len));
            out.write(raw.data() + body_offset,
                      static_cast<std::streamsize>(take));
            received += take;
        }
        std::array<char, kStreamChunkBytes> chunk{};
        while (received < content_len) {
            const size_t want = static_cast<size_t>(
                std::min<uint64_t>(content_len - received, chunk.size()));
            const ssize_t n = io.Read(chunk.data(), want);
            if (n <= 0) {
                out.flush();
                out.close();
                SendResponse(io, 400, "Bad Request", "text/plain",
                             "truncated patch chunk\n", &bytes_sent_total_,
                             &errors_total_);
                return;
            }
            bytes_recv_total_.fetch_add(static_cast<uint64_t>(n),
                                        std::memory_order_relaxed);
            out.write(chunk.data(), n);
            received += static_cast<uint64_t>(n);
        }
        out.flush();
        const bool ok_io = static_cast<bool>(out);
        out.close();
        if (!ok_io) {
            SendResponse(io, 500, "Internal Server Error", "text/plain",
                         "write part failed\n", &bytes_sent_total_,
                         &errors_total_);
            return;
        }

        const uint64_t new_offset = current_size + received;
        patch_chunks_total_.fetch_add(1U, std::memory_order_relaxed);

        const std::string is_final_hdr =
            FindHeader(rest_headers, "x-upload-final");
        const std::string total_hdr =
            FindHeader(rest_headers, "x-upload-total-length");
        bool is_final = (is_final_hdr == "1" || is_final_hdr == "true");
        if (!is_final && !total_hdr.empty()) {
            try {
                if (new_offset >= std::stoull(total_hdr)) {
                    is_final = true;
                }
            } catch (...) {
            }
        }

        if (is_final) {
            std::string actual_sha;
            if (!common::Sha256File(part, &actual_sha)) {
                SendResponse(io, 500, "Internal Server Error", "text/plain",
                             "hash part failed\n", &bytes_sent_total_,
                             &errors_total_);
                return;
            }
            const std::string expected_sha =
                FindHeader(rest_headers, "x-content-sha256");
            if (!expected_sha.empty()) {
                std::string exp_lower = expected_sha;
                std::transform(exp_lower.begin(), exp_lower.end(),
                               exp_lower.begin(), [](unsigned char c) {
                                   return static_cast<char>(std::tolower(c));
                               });
                if (!common::ConstantTimeEquals(actual_sha, exp_lower)) {
                    std::filesystem::remove(part, ec);
                    SendResponse(io, 400, "Bad Request", "text/plain",
                                 "sha256 mismatch\n", &bytes_sent_total_,
                                 &errors_total_);
                    return;
                }
            }
            std::filesystem::rename(part, dst, ec);
            if (ec) {
                SendResponse(io, 500, "Internal Server Error", "text/plain",
                             "rename part failed\n", &bytes_sent_total_,
                             &errors_total_);
                return;
            }
            put_episodes_total_.fetch_add(1U, std::memory_order_relaxed);
            std::ostringstream xh;
            xh << "X-Upload-Offset: " << new_offset
               << "\r\nX-Upload-Complete: 1\r\n";
            SendResponseWithHeaders(
                io, 200, "OK", "application/json", xh.str(),
                "{\"status\":\"stored\",\"sha256\":\"" + actual_sha + "\"}\n",
                false, &bytes_sent_total_, &errors_total_);
            return;
        }

        std::ostringstream xh;
        xh << "X-Upload-Offset: " << new_offset
           << "\r\nX-Upload-Complete: 0\r\n";
        SendResponseWithHeaders(
            io, 204, "No Content", "text/plain", xh.str(), "", false,
            &bytes_sent_total_, &errors_total_);
        return;
    }

    SendResponse(io, 405, "Method Not Allowed", "text/plain",
                 "method not allowed\n", &bytes_sent_total_, &errors_total_);
}

}  // namespace cloud
}  // namespace autoloop
