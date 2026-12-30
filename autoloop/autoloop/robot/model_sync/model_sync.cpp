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

#include "robot/model_sync/model_sync.hpp"

#include <algorithm>
#include <cctype>
#include <filesystem>

#include "common/base/ed25519_util.hpp"
#include "common/base/hash_util.hpp"
#include "common/base/path_util.hpp"
#include "robot/model_sync/model_fetcher.hpp"

namespace autoloop {
namespace robot {
namespace {

bool IsSafeVersion(const std::string& v) {
    return !v.empty() && v.find('/') == std::string::npos &&
           v.find('\\') == std::string::npos &&
           v.find("..") == std::string::npos;
}

std::string ToLower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return s;
}

bool HexEqual(const std::string& a, const std::string& b) {
    if (a.empty() || a.size() != b.size()) {
        return false;
    }
    return common::ConstantTimeEquals(ToLower(a), ToLower(b));
}

}  // namespace

ModelSync::ModelSync(std::string registry_root, std::string cache_root)
    : registry_(std::move(registry_root)), cache_root_(std::move(cache_root)) {}

common::Status ModelSync::Sync(const std::string& src_artifact,
                               const std::string& version) {
    if (!IsSafeVersion(version)) {
        return common::Status::Error("invalid version");
    }
    common::EnsureDirectory(cache_root_);
    const auto dst = common::JoinPath(cache_root_, version);
    auto st = FetchModel(src_artifact, dst);
    if (!st.ok()) return st;
    return registry_.SwitchTo(version);
}

common::Status ModelSync::SyncVerified(const std::string& src_artifact,
                                       const std::string& version,
                                       const std::string& expected_sha256) {
    if (!IsSafeVersion(version)) {
        return common::Status::Error("invalid version");
    }
    if (expected_sha256.empty()) {
        return common::Status::Error("empty expected_sha256");
    }
    common::EnsureDirectory(cache_root_);
    const auto dst = common::JoinPath(cache_root_, version);
    auto st = FetchModel(src_artifact, dst);
    if (!st.ok()) {
        return st;
    }
    std::string actual_sha;
    if (!common::Sha256File(dst, &actual_sha) ||
        !HexEqual(actual_sha, expected_sha256)) {
        std::error_code ec;
        std::filesystem::remove(dst, ec);
        return common::Status::Error("artifact sha256 mismatch");
    }
    return registry_.SwitchTo(version);
}

common::Status ModelSync::SyncAuthenticated(
    const std::string& src_artifact, const std::string& version,
    const std::string& expected_sha256, const std::string& dataset_id,
    const std::string& signature_hex, const std::string& signing_key) {
    if (!IsSafeVersion(version) || expected_sha256.empty() ||
        signature_hex.empty() || signing_key.empty()) {
        return common::Status::Error("missing auth parameters");
    }
    const std::string canonical =
        version + "|" + dataset_id + "|" + ToLower(expected_sha256);
    const std::string expected_sig =
        common::HmacSha256Hex(signing_key, canonical);
    if (!HexEqual(expected_sig, signature_hex)) {
        return common::Status::Error("manifest signature verification failed");
    }
    return SyncVerified(src_artifact, version, expected_sha256);
}

common::Status ModelSync::SyncEd25519(const std::string& src_artifact,
                                      const std::string& version,
                                      const std::string& expected_sha256,
                                      const std::string& dataset_id,
                                      const std::string& signature_hex,
                                      const std::string& public_key_hex) {
    if (!IsSafeVersion(version) || expected_sha256.empty() ||
        signature_hex.empty() || public_key_hex.empty()) {
        return common::Status::Error("missing ed25519 auth parameters");
    }
    const std::string canonical =
        version + "|" + dataset_id + "|" + ToLower(expected_sha256);
    if (!common::Ed25519VerifyHex(public_key_hex, canonical, signature_hex)) {
        return common::Status::Error("ed25519 signature verification failed");
    }
    return SyncVerified(src_artifact, version, expected_sha256);
}

common::Status Ed25519KeyRing::AddTrustedKey(
    const std::string& key_id, const std::string& public_key_hex) {
    if (key_id.empty() || public_key_hex.size() != 64U) {
        return common::Status::Error("invalid key_id or ed25519 public key");
    }
    if (revoked_.count(key_id) > 0) {
        return common::Status::Error("cannot add revoked key_id: " + key_id);
    }
    keys_[key_id] = public_key_hex;
    return common::Status::OK();
}

void Ed25519KeyRing::RevokeKey(const std::string& key_id) {
    if (key_id.empty()) return;
    keys_.erase(key_id);
    revoked_.insert(key_id);
}

bool Ed25519KeyRing::IsRevoked(const std::string& key_id) const {
    return revoked_.count(key_id) > 0;
}

bool Ed25519KeyRing::Verify(const std::string& key_id,
                            const std::string& canonical_payload,
                            const std::string& signature_hex) const {
    if (key_id.empty() || IsRevoked(key_id)) {
        return false;
    }
    auto it = keys_.find(key_id);
    if (it == keys_.end()) {
        return false;
    }
    return common::Ed25519VerifyHex(it->second, canonical_payload,
                                    signature_hex);
}

size_t Ed25519KeyRing::ActiveKeyCount() const { return keys_.size(); }

common::Status ModelSync::SyncWithKeyRing(
    const std::string& src_artifact, const std::string& version,
    const std::string& expected_sha256, const std::string& dataset_id,
    const std::string& key_id, const std::string& signature_hex,
    const Ed25519KeyRing& key_ring, const std::string& ca_cert_pem,
    const std::string& client_cert_pem, const std::string& client_key_pem) {
    if (!IsSafeVersion(version) || expected_sha256.empty() || key_id.empty() ||
        signature_hex.empty()) {
        return common::Status::Error("missing keyring auth parameters");
    }
    if (key_ring.IsRevoked(key_id)) {
        return common::Status::Error("signing key_id revoked: " + key_id);
    }
    const std::string canonical =
        version + "|" + dataset_id + "|" + ToLower(expected_sha256);
    if (!key_ring.Verify(key_id, canonical, signature_hex)) {
        return common::Status::Error("keyring ed25519 verification failed");
    }
    common::EnsureDirectory(cache_root_);
    const auto dst = common::JoinPath(cache_root_, version);
    auto st = FetchModel(src_artifact, dst, ca_cert_pem, client_cert_pem,
                         client_key_pem);
    if (!st.ok()) {
        return st;
    }
    std::string actual_sha;
    if (!common::Sha256File(dst, &actual_sha) ||
        !HexEqual(actual_sha, expected_sha256)) {
        std::error_code ec;
        std::filesystem::remove(dst, ec);
        return common::Status::Error("artifact sha256 mismatch");
    }
    return registry_.SwitchTo(version);
}

}  // namespace robot
}  // namespace autoloop
