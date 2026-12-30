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
 * @file object_store.hpp
 * @brief Pluggable cloud object storage abstraction (POSIX local & S3/HTTP-compatible).
 */

#include <string>
#include <vector>

#include "common/base/status.hpp"

namespace autoloop {
namespace cloud {

/**
 * @brief Storage backend interface decoupling cloud pipeline from local disk vs S3/OSS/MinIO.
 */
class IObjectStore {
public:
    virtual ~IObjectStore() = default;

    /// Upload a local file to object key atomically with optional SHA-256 verification.
    virtual common::Status PutFile(const std::string& key,
                                   const std::string& local_src_path,
                                   const std::string& expected_sha256 = "") = 0;

    /// Download object key to local_dst_path atomically.
    virtual common::Status GetFile(const std::string& key,
                                   const std::string& local_dst_path) const = 0;

    virtual bool Exists(const std::string& key) const = 0;
    virtual common::Status Delete(const std::string& key) = 0;
    virtual std::vector<std::string> List(const std::string& prefix) const = 0;
};

/**
 * @brief Atomic POSIX filesystem implementation of IObjectStore with traversal guards.
 */
class LocalPosixObjectStore final : public IObjectStore {
public:
    explicit LocalPosixObjectStore(std::string root_dir);

    common::Status PutFile(const std::string& key,
                           const std::string& local_src_path,
                           const std::string& expected_sha256 = "") override;
    common::Status GetFile(const std::string& key,
                           const std::string& local_dst_path) const override;
    bool Exists(const std::string& key) const override;
    common::Status Delete(const std::string& key) override;
    std::vector<std::string> List(const std::string& prefix) const override;

private:
    bool ResolveSafe(const std::string& key, std::string* full_path) const;
    std::string root_dir_;
};

/**
 * @brief Connection & authentication config for S3-compatible object stores
 *        (AWS S3, MinIO, Ceph RGW, Cloudflare R2, Aliyun OSS S3 gateway).
 */
struct S3Config {
    std::string endpoint_url;     ///< e.g. "http://127.0.0.1:9000" or "https://s3.us-east-1.amazonaws.com".
    std::string bucket;           ///< Target bucket name.
    std::string region{"us-east-1"};
    std::string access_key;       ///< AWS Access Key ID.
    std::string secret_key;       ///< AWS Secret Access Key.
    std::string ca_cert_pem;      ///< Optional CA bundle for HTTPS/mTLS.
    std::string client_cert_pem;  ///< Optional mTLS client cert.
    std::string client_key_pem;   ///< Optional mTLS client key.
    bool verify_tls_peer{true};
    long timeout_sec{60};
};

/**
 * @brief Signed AWS Signature Version 4 request headers.
 */
struct SigV4Headers {
    std::string host;
    std::string amz_date;
    std::string payload_sha256;
    std::string authorization;
};

/**
 * @brief Native C++20 S3-compatible IObjectStore using libcurl + AWS SigV4 signing.
 */
class S3CompatibleObjectStore final : public IObjectStore {
public:
    explicit S3CompatibleObjectStore(S3Config config);

    common::Status PutFile(const std::string& key,
                           const std::string& local_src_path,
                           const std::string& expected_sha256 = "") override;
    common::Status GetFile(const std::string& key,
                           const std::string& local_dst_path) const override;
    bool Exists(const std::string& key) const override;
    common::Status Delete(const std::string& key) override;
    std::vector<std::string> List(const std::string& prefix) const override;

    static bool Available();

    /// Compute deterministic AWS Signature Version 4 headers (pure C++, RFC-compliant).
    static SigV4Headers BuildSigV4Headers(
        const std::string& method, const std::string& host,
        const std::string& canonical_uri, const std::string& canonical_query,
        const std::string& payload_sha256, const std::string& region,
        const std::string& access_key, const std::string& secret_key,
        const std::string& amz_date_utc);

private:
    bool BuildObjectUrl(const std::string& key, std::string* url_out,
                        std::string* canonical_uri_out) const;
    std::string ExtractHost() const;

    S3Config cfg_;
};

}  // namespace cloud
}  // namespace autoloop
