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
 * @file trace_index.cpp
 * @brief Persistent multi-key episode trace index (atomic JSONL persistence).
 */

#include "cloud/diagnostics/trace_index/trace_index.hpp"

#include <filesystem>
#include <fstream>
#include <sstream>

#include "common/base/json_util.hpp"
#include "common/base/path_util.hpp"

namespace autoloop {
namespace cloud {

common::Status TraceIndex::Init() {
    std::lock_guard<std::mutex> lock(mu_);
    ok_ = true;
    return common::Status::OK();
}

common::Status TraceIndex::Init(const std::string& index_path) {
    std::lock_guard<std::mutex> lock(mu_);
    index_path_ = index_path;
    by_episode_.clear();
    if (!index_path_.empty() && common::PathExists(index_path_)) {
        std::ifstream in(index_path_);
        if (!in) {
            return common::Status::Error("read trace index");
        }
        std::string line;
        while (std::getline(in, line)) {
            if (line.empty()) continue;
            TraceEntry e;
            if (!common::JsonGetString(line, "episode_id", &e.episode_id) ||
                e.episode_id.empty()) {
                continue;
            }
            common::JsonGetString(line, "robot_id", &e.robot_id);
            common::JsonGetString(line, "git_sha", &e.git_sha);
            common::JsonGetString(line, "policy_version", &e.policy_version);
            common::JsonGetString(line, "artifact_path", &e.artifact_path);
            by_episode_[e.episode_id] = std::move(e);
        }
    }
    ok_ = true;
    return common::Status::OK();
}

common::Status TraceIndex::Index(const TraceEntry& entry) {
    if (entry.episode_id.empty()) {
        return common::Status::Error("empty episode_id");
    }
    std::lock_guard<std::mutex> lock(mu_);
    by_episode_[entry.episode_id] = entry;
    ok_ = true;
    return common::Status::OK();
}

common::Status TraceIndex::Save() const {
    std::lock_guard<std::mutex> lock(mu_);
    if (index_path_.empty()) {
        return common::Status::OK();
    }
    const std::string dir = common::DirName(index_path_);
    if (!dir.empty() && !common::EnsureDirectory(dir)) {
        return common::Status::Error("mkdir trace index dir");
    }
    std::ostringstream oss;
    for (const auto& [_, e] : by_episode_) {
        oss << common::JsonObject({
                   {"episode_id", e.episode_id},
                   {"robot_id", e.robot_id},
                   {"git_sha", e.git_sha},
                   {"policy_version", e.policy_version},
                   {"artifact_path", e.artifact_path},
               })
            << '\n';
    }
    const std::string tmp = index_path_ + ".tmp";
    if (!common::WriteFile(tmp, oss.str())) {
        return common::Status::Error("write trace index tmp");
    }
    std::error_code ec;
    std::filesystem::rename(tmp, index_path_, ec);
    if (ec) {
        std::filesystem::remove(tmp, ec);
        return common::Status::Error("rename trace index");
    }
    return common::Status::OK();
}

std::optional<TraceEntry> TraceIndex::FindByEpisode(
    const std::string& episode_id) const {
    std::lock_guard<std::mutex> lock(mu_);
    auto it = by_episode_.find(episode_id);
    if (it == by_episode_.end()) {
        return std::nullopt;
    }
    return it->second;
}

std::vector<TraceEntry> TraceIndex::FindByRobot(
    const std::string& robot_id) const {
    std::lock_guard<std::mutex> lock(mu_);
    std::vector<TraceEntry> out;
    for (const auto& [_, e] : by_episode_) {
        if (e.robot_id == robot_id) {
            out.push_back(e);
        }
    }
    return out;
}

std::vector<TraceEntry> TraceIndex::FindByGitSha(
    const std::string& git_sha) const {
    std::lock_guard<std::mutex> lock(mu_);
    std::vector<TraceEntry> out;
    for (const auto& [_, e] : by_episode_) {
        if (e.git_sha == git_sha) {
            out.push_back(e);
        }
    }
    return out;
}

size_t TraceIndex::size() const {
    std::lock_guard<std::mutex> lock(mu_);
    return by_episode_.size();
}

}  // namespace cloud
}  // namespace autoloop
