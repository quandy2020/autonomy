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
 * @file trace_index.hpp
 * @brief Persistent multi-key episode trace index (episode_id, robot_id, git_sha).
 */

#include <cstddef>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include "common/base/status.hpp"

namespace autoloop {
namespace cloud {

struct TraceEntry {
    std::string episode_id;
    std::string robot_id;
    std::string git_sha;
    std::string policy_version;
    std::string artifact_path;
};

class TraceIndex {
public:
    common::Status Init();
    common::Status Init(const std::string& index_path);

    common::Status Index(const TraceEntry& entry);
    common::Status Save() const;

    std::optional<TraceEntry> FindByEpisode(const std::string& episode_id) const;
    std::vector<TraceEntry> FindByRobot(const std::string& robot_id) const;
    std::vector<TraceEntry> FindByGitSha(const std::string& git_sha) const;
    size_t size() const;
    bool ok() const { return ok_; }

private:
    bool ok_{false};
    std::string index_path_;
    mutable std::mutex mu_;
    std::unordered_map<std::string, TraceEntry> by_episode_;
};

}  // namespace cloud
}  // namespace autoloop
