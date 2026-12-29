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

}  // namespace robot
}  // namespace autoloop
