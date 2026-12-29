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
 * @file metadata_store.cpp
 * @brief Persistent episode metadata index with atomic JSONL persistence.
 */

#include "cloud/governance/metadata_store/metadata_store.hpp"

#include <filesystem>
#include <sstream>

#include "common/base/json_util.hpp"
#include "common/base/path_util.hpp"

namespace autoloop {
namespace cloud {

common::Status MetadataStore::Init() {
    std::lock_guard<std::mutex> lock(mu_);
    ok_ = true;
    return common::Status::OK();
}

common::Status MetadataStore::Init(const std::string& store_path) {
    std::lock_guard<std::mutex> lock(mu_);
    store_path_ = store_path;
    records_.clear();
    if (!store_path_.empty() && common::PathExists(store_path_)) {
        std::string content;
        if (!common::ReadFile(store_path_, &content)) {
            return common::Status::Error("read metadata store");
        }
        std::istringstream in(content);
        std::string line;
        while (std::getline(in, line)) {
            if (line.empty()) {
                continue;
            }
            EpisodeMetaRecord r;
            std::string prio;
            std::string adm;
            if (!common::JsonGetString(line, "episode_id", &r.episode_id) ||
                r.episode_id.empty()) {
                continue;
            }
            common::JsonGetString(line, "robot_id", &r.robot_id);
            common::JsonGetString(line, "policy_version", &r.policy_version);
            common::JsonGetString(line, "env_version", &r.env_version);
            common::JsonGetString(line, "git_sha", &r.git_sha);
            common::JsonGetString(line, "seed", &r.seed);
            common::JsonGetString(line, "content_sha256", &r.content_sha256);
            if (common::JsonGetString(line, "priority", &prio) && !prio.empty()) {
                try {
                    r.priority = std::stoi(prio);
                } catch (...) {
                    r.priority = 0;
                }
            }
            if (common::JsonGetString(line, "admitted", &adm)) {
                r.admitted = (adm == "true" || adm == "1");
            }
            records_[r.episode_id] = std::move(r);
        }
    }
    ok_ = true;
    return common::Status::OK();
}

common::Status MetadataStore::Put(const common::EpisodeSidecar& sidecar) {
    EpisodeMetaRecord r;
    r.episode_id = sidecar.episode_id();
    r.robot_id = sidecar.robot_id();
    r.policy_version = sidecar.version().policy_version();
    r.env_version = sidecar.version().env_version();
    r.git_sha = sidecar.version().git_sha();
    r.seed = sidecar.version().seed();
    r.content_sha256 = sidecar.content_sha256();
    r.priority = sidecar.priority();
    r.admitted = sidecar.admitted();
    return PutRecord(r);
}

common::Status MetadataStore::PutRecord(const EpisodeMetaRecord& record) {
    if (record.episode_id.empty()) {
        return common::Status::Error("empty episode_id");
    }
    std::lock_guard<std::mutex> lock(mu_);
    records_[record.episode_id] = record;
    ok_ = true;
    return common::Status::OK();
}

std::optional<EpisodeMetaRecord> MetadataStore::Get(
    const std::string& episode_id) const {
    std::lock_guard<std::mutex> lock(mu_);
    auto it = records_.find(episode_id);
    if (it == records_.end()) {
        return std::nullopt;
    }
    return it->second;
}

std::vector<EpisodeMetaRecord> MetadataStore::QueryAdmitted() const {
    std::lock_guard<std::mutex> lock(mu_);
    std::vector<EpisodeMetaRecord> out;
    for (const auto& [_, r] : records_) {
        if (r.admitted) {
            out.push_back(r);
        }
    }
    return out;
}

std::vector<EpisodeMetaRecord> MetadataStore::QueryByPolicy(
    const std::string& policy_version) const {
    std::lock_guard<std::mutex> lock(mu_);
    std::vector<EpisodeMetaRecord> out;
    for (const auto& [_, r] : records_) {
        if (r.policy_version == policy_version) {
            out.push_back(r);
        }
    }
    return out;
}

common::Status MetadataStore::Save() const {
    std::lock_guard<std::mutex> lock(mu_);
    if (store_path_.empty()) {
        return common::Status::OK();
    }
    const std::string dir = common::DirName(store_path_);
    if (!dir.empty() && !common::EnsureDirectory(dir)) {
        return common::Status::Error("mkdir metadata dir");
    }
    std::ostringstream oss;
    for (const auto& [_, r] : records_) {
        oss << common::JsonObject({
                   {"episode_id", r.episode_id},
                   {"robot_id", r.robot_id},
                   {"policy_version", r.policy_version},
                   {"env_version", r.env_version},
                   {"git_sha", r.git_sha},
                   {"seed", r.seed},
                   {"content_sha256", r.content_sha256},
                   {"priority", std::to_string(r.priority)},
                   {"admitted", r.admitted ? "true" : "false"},
               })
            << '\n';
    }
    const std::string tmp = store_path_ + ".tmp";
    if (!common::WriteFile(tmp, oss.str())) {
        return common::Status::Error("write metadata tmp");
    }
    std::error_code ec;
    std::filesystem::rename(tmp, store_path_, ec);
    if (ec) {
        std::filesystem::remove(tmp, ec);
        return common::Status::Error("rename metadata store");
    }
    return common::Status::OK();
}

size_t MetadataStore::size() const {
    std::lock_guard<std::mutex> lock(mu_);
    return records_.size();
}

}  // namespace cloud
}  // namespace autoloop
