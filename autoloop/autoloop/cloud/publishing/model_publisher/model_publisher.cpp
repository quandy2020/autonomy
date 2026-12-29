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
 * @file model_publisher.cpp
 * @brief Gate-enforced atomic model publisher for robot model_sync delivery.
 */

#include "cloud/publishing/model_publisher/model_publisher.hpp"

#include <algorithm>
#include <cctype>
#include <filesystem>

#include "common/base/hash_util.hpp"
#include "common/base/json_util.hpp"
#include "common/base/path_util.hpp"

namespace autoloop {
namespace cloud {
namespace {

bool IsSafeVersion(const std::string& v) {
    return !v.empty() && v.find('/') == std::string::npos &&
           v.find('\\') == std::string::npos &&
           v.find("..") == std::string::npos;
}

bool HexEqual(const std::string& a, const std::string& b) {
    if (a.size() != b.size() || a.empty()) {
        return false;
    }
    return std::equal(a.begin(), a.end(), b.begin(), [](char x, char y) {
        return std::tolower(static_cast<unsigned char>(x)) ==
               std::tolower(static_cast<unsigned char>(y));
    });
}

}  // namespace

common::Status ModelPublisher::Init() {
    ok_ = true;
    return common::Status::OK();
}

common::Status ModelPublisher::Publish(const PublishRequest& req,
                                       std::string* published_artifact) {
    if (!req.safety_ok || !req.regression_ok || !req.replay_ok) {
        return common::Status::Error("publish gate failed");
    }
    if (!IsSafeVersion(req.version) || req.src_artifact.empty() ||
        req.publish_root.empty() || req.expected_sha256.empty()) {
        return common::Status::Error("invalid publish request");
    }
    std::string actual_sha;
    if (!common::Sha256File(req.src_artifact, &actual_sha)) {
        return common::Status::Error("hash artifact failed");
    }
    if (!HexEqual(actual_sha, req.expected_sha256)) {
        return common::Status::Error("artifact sha256 mismatch");
    }
    const std::string ver_dir = common::JoinPath(req.publish_root, req.version);
    if (!common::EnsureDirectory(ver_dir)) {
        return common::Status::Error("mkdir publish dir");
    }
    const std::string dst_bin = common::JoinPath(ver_dir, "model.bin");
    const std::string tmp_bin = dst_bin + ".tmp";
    if (!common::CopyFile(req.src_artifact, tmp_bin)) {
        std::error_code ec;
        std::filesystem::remove(tmp_bin, ec);
        return common::Status::Error("copy artifact");
    }
    std::error_code ec;
    std::filesystem::rename(tmp_bin, dst_bin, ec);
    if (ec) {
        std::filesystem::remove(tmp_bin, ec);
        return common::Status::Error("rename artifact");
    }
    const std::string manifest = common::JsonObject({
                                     {"version", req.version},
                                     {"model_sha256", actual_sha},
                                     {"dataset_id", req.dataset_id},
                                     {"artifact", "model.bin"},
                                 }) +
                                 "\n";
    const std::string man_path = common::JoinPath(ver_dir, "manifest.json");
    const std::string tmp_man = man_path + ".tmp";
    if (!common::WriteFile(tmp_man, manifest)) {
        return common::Status::Error("write manifest");
    }
    std::filesystem::rename(tmp_man, man_path, ec);
    if (ec) {
        std::filesystem::remove(tmp_man, ec);
        return common::Status::Error("rename manifest");
    }
    if (published_artifact != nullptr) {
        *published_artifact = dst_bin;
    }
    ok_ = true;
    return common::Status::OK();
}

}  // namespace cloud
}  // namespace autoloop
