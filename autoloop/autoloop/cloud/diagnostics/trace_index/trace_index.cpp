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
 * @brief Multi-key episode trace index (episode_id, robot_id, git_sha).
 */

#include "cloud/diagnostics/trace_index/trace_index.hpp"

namespace autoloop {
namespace cloud {

common::Status TraceIndex::Init() {
    std::lock_guard<std::mutex> lock(mu_);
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
