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
 * @file dedup.cpp
 * @brief Episode content-hash and episode-id de-duplication with atomic persistence.
 */

#include "cloud/ingestion/dedup/dedup.hpp"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <sstream>

#include "common/base/json_util.hpp"
#include "common/base/path_util.hpp"

namespace autoloop {
namespace cloud {

std::string Dedup::NormalizeHex(const std::string& s) {
    std::string out;
    out.reserve(s.size());
    for (unsigned char c : s) {
        if (!std::isspace(c)) {
            out.push_back(static_cast<char>(std::tolower(c)));
        }
    }
    return out;
}

common::Status Dedup::Init() {
    std::lock_guard<std::mutex> lock(mu_);
    ok_ = true;
    return common::Status::OK();
}

common::Status Dedup::Init(const std::string& index_path) {
    std::lock_guard<std::mutex> lock(mu_);
    index_path_ = index_path;
    hash_to_episode_.clear();
    episode_ids_.clear();
    duplicates_rejected_ = 0;

    if (!index_path_.empty() && common::PathExists(index_path_)) {
        std::string content;
        if (!common::ReadFile(index_path_, &content)) {
            return common::Status::Error("read dedup index");
        }
        std::istringstream in(content);
        std::string line;
        while (std::getline(in, line)) {
            if (line.empty()) {
                continue;
            }
            std::string ep_id;
            std::string sha;
            if (common::JsonGetString(line, "episode_id", &ep_id) &&
                common::JsonGetString(line, "content_sha256", &sha) &&
                !ep_id.empty() && !sha.empty()) {
                const std::string norm = NormalizeHex(sha);
                hash_to_episode_[norm] = ep_id;
                episode_ids_.insert(ep_id);
            }
        }
    }
    ok_ = true;
    return common::Status::OK();
}

bool Dedup::IsDuplicate(const std::string& content_sha256,
                        const std::string& episode_id) const {
    std::lock_guard<std::mutex> lock(mu_);
    const std::string norm = NormalizeHex(content_sha256);
    if (!norm.empty() && hash_to_episode_.count(norm) > 0) {
        return true;
    }
    if (!episode_id.empty() && episode_ids_.count(episode_id) > 0) {
        return true;
    }
    return false;
}

common::Status Dedup::Record(const std::string& episode_id,
                             const std::string& content_sha256) {
    if (episode_id.empty()) {
        return common::Status::Error("empty episode_id");
    }
    const std::string norm = NormalizeHex(content_sha256);
    if (norm.empty()) {
        return common::Status::Error("empty content_sha256");
    }
    std::lock_guard<std::mutex> lock(mu_);
    if (hash_to_episode_.count(norm) > 0 || episode_ids_.count(episode_id) > 0) {
        ++duplicates_rejected_;
        return common::Status::Error("duplicate");
    }
    hash_to_episode_.emplace(norm, episode_id);
    episode_ids_.insert(episode_id);
    ok_ = true;
    return common::Status::OK();
}

common::Status Dedup::Save() const {
    std::lock_guard<std::mutex> lock(mu_);
    if (index_path_.empty()) {
        return common::Status::OK();
    }
    const std::string dir = common::DirName(index_path_);
    if (!dir.empty() && !common::EnsureDirectory(dir)) {
        return common::Status::Error("mkdir dedup dir");
    }
    std::ostringstream oss;
    for (const auto& [sha, ep] : hash_to_episode_) {
        oss << common::JsonObject({{"episode_id", ep}, {"content_sha256", sha}})
            << '\n';
    }
    const std::string tmp = index_path_ + ".tmp";
    if (!common::WriteFile(tmp, oss.str())) {
        return common::Status::Error("write dedup tmp");
    }
    std::error_code ec;
    std::filesystem::rename(tmp, index_path_, ec);
    if (ec) {
        std::filesystem::remove(tmp, ec);
        return common::Status::Error("rename dedup index");
    }
    return common::Status::OK();
}

size_t Dedup::size() const {
    std::lock_guard<std::mutex> lock(mu_);
    return hash_to_episode_.size();
}

uint64_t Dedup::duplicates_rejected() const {
    std::lock_guard<std::mutex> lock(mu_);
    return duplicates_rejected_;
}

}  // namespace cloud
}  // namespace autoloop
