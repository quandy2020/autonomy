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
 * @file model_registry.cpp
 * @brief Persistent cloud model version registry with promotion and deprecation.
 */

#include "cloud/publishing/model_registry/model_registry.hpp"

#include <filesystem>
#include <sstream>

#include "common/base/json_util.hpp"
#include "common/base/path_util.hpp"

namespace autoloop {
namespace cloud {
namespace {

bool IsValidVersion(const std::string& v) {
    return !v.empty() && v.find('/') == std::string::npos &&
           v.find('\\') == std::string::npos &&
           v.find("..") == std::string::npos;
}

}  // namespace

common::Status ModelRegistry::Init() {
    std::lock_guard<std::mutex> lock(mu_);
    ok_ = true;
    return common::Status::OK();
}

common::Status ModelRegistry::Init(const std::string& registry_path) {
    std::lock_guard<std::mutex> lock(mu_);
    registry_path_ = registry_path;
    models_.clear();
    latest_promoted_.clear();
    if (!registry_path_.empty() && common::PathExists(registry_path_)) {
        std::string content;
        if (!common::ReadFile(registry_path_, &content)) {
            return common::Status::Error("read model registry");
        }
        std::istringstream in(content);
        std::string line;
        while (std::getline(in, line)) {
            if (line.empty()) continue;
            ModelRecord r;
            if (!common::JsonGetString(line, "version", &r.version) ||
                !IsValidVersion(r.version)) {
                continue;
            }
            common::JsonGetString(line, "artifact_path", &r.artifact_path);
            common::JsonGetString(line, "model_sha256", &r.model_sha256);
            common::JsonGetString(line, "dataset_id", &r.dataset_id);
            common::JsonGetString(line, "git_sha", &r.git_sha);
            common::JsonGetString(line, "stage", &r.stage);
            if (r.stage == "promoted") {
                latest_promoted_ = r.version;
            }
            models_[r.version] = std::move(r);
        }
    }
    ok_ = true;
    return common::Status::OK();
}

common::Status ModelRegistry::Register(const ModelRecord& record) {
    if (!IsValidVersion(record.version)) {
        return common::Status::Error("invalid version");
    }
    if (record.model_sha256.empty() || record.dataset_id.empty()) {
        return common::Status::Error("missing model_sha256 or dataset_id");
    }
    std::lock_guard<std::mutex> lock(mu_);
    if (models_.count(record.version) > 0) {
        return common::Status::Error("version already exists");
    }
    models_[record.version] = record;
    if (record.stage == "promoted") {
        latest_promoted_ = record.version;
    }
    ok_ = true;
    return common::Status::OK();
}

common::Status ModelRegistry::Promote(const std::string& version) {
    std::lock_guard<std::mutex> lock(mu_);
    auto it = models_.find(version);
    if (it == models_.end()) {
        return common::Status::Error("version not found");
    }
    it->second.stage = "promoted";
    latest_promoted_ = version;
    return common::Status::OK();
}

common::Status ModelRegistry::Deprecate(const std::string& version) {
    std::lock_guard<std::mutex> lock(mu_);
    auto it = models_.find(version);
    if (it == models_.end()) {
        return common::Status::Error("version not found");
    }
    it->second.stage = "deprecated";
    if (latest_promoted_ == version) {
        latest_promoted_.clear();
    }
    return common::Status::OK();
}

std::optional<ModelRecord> ModelRegistry::Get(
    const std::string& version) const {
    std::lock_guard<std::mutex> lock(mu_);
    auto it = models_.find(version);
    if (it == models_.end()) {
        return std::nullopt;
    }
    return it->second;
}

std::optional<ModelRecord> ModelRegistry::LatestPromoted() const {
    std::lock_guard<std::mutex> lock(mu_);
    if (latest_promoted_.empty()) {
        return std::nullopt;
    }
    auto it = models_.find(latest_promoted_);
    if (it == models_.end() || it->second.stage != "promoted") {
        return std::nullopt;
    }
    return it->second;
}

common::Status ModelRegistry::Save() const {
    std::lock_guard<std::mutex> lock(mu_);
    if (registry_path_.empty()) {
        return common::Status::OK();
    }
    const std::string dir = common::DirName(registry_path_);
    if (!dir.empty() && !common::EnsureDirectory(dir)) {
        return common::Status::Error("mkdir registry dir");
    }
    std::ostringstream oss;
    for (const auto& [_, r] : models_) {
        oss << common::JsonObject({
                   {"version", r.version},
                   {"artifact_path", r.artifact_path},
                   {"model_sha256", r.model_sha256},
                   {"dataset_id", r.dataset_id},
                   {"git_sha", r.git_sha},
                   {"stage", r.stage},
               })
            << '\n';
    }
    const std::string tmp = registry_path_ + ".tmp";
    if (!common::WriteFile(tmp, oss.str())) {
        return common::Status::Error("write registry tmp");
    }
    std::error_code ec;
    std::filesystem::rename(tmp, registry_path_, ec);
    if (ec) {
        std::filesystem::remove(tmp, ec);
        return common::Status::Error("rename registry");
    }
    return common::Status::OK();
}

size_t ModelRegistry::size() const {
    std::lock_guard<std::mutex> lock(mu_);
    return models_.size();
}

}  // namespace cloud
}  // namespace autoloop
