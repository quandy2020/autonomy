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

bool HexEqual(const std::string& a, const std::string& b) {
    if (a.empty() || a.size() != b.size()) {
        return false;
    }
    return std::equal(a.begin(), a.end(), b.begin(), [](char x, char y) {
        return std::tolower(static_cast<unsigned char>(x)) ==
               std::tolower(static_cast<unsigned char>(y));
    });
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

}  // namespace robot
}  // namespace autoloop
