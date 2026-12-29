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
 * @file success_pool.cpp
 * @brief Stratified pool of admitted successful episodes for training.
 */

#include "cloud/governance/success_pool/success_pool.hpp"

namespace autoloop {
namespace cloud {

common::Status SuccessPool::Init() {
    std::lock_guard<std::mutex> lock(mu_);
    ok_ = true;
    return common::Status::OK();
}

common::Status SuccessPool::Add(const SuccessEntry& entry,
                                size_t max_per_scene) {
    if (entry.episode_id.empty()) {
        return common::Status::Error("empty episode_id");
    }
    std::lock_guard<std::mutex> lock(mu_);
    if (ids_.count(entry.episode_id) > 0) {
        return common::Status::Error("duplicate");
    }
    const std::string scene =
        entry.scene_tag.empty() ? "default" : entry.scene_tag;
    if (max_per_scene > 0 && scene_counts_[scene] >= max_per_scene) {
        return common::Status::Error("scene quota reached");
    }
    ids_.insert(entry.episode_id);
    ++scene_counts_[scene];
    entries_.push_back(entry);
    ok_ = true;
    return common::Status::OK();
}

bool SuccessPool::Contains(const std::string& episode_id) const {
    std::lock_guard<std::mutex> lock(mu_);
    return ids_.count(episode_id) > 0;
}

std::vector<SuccessEntry> SuccessPool::List() const {
    std::lock_guard<std::mutex> lock(mu_);
    return entries_;
}

size_t SuccessPool::size() const {
    std::lock_guard<std::mutex> lock(mu_);
    return entries_.size();
}

}  // namespace cloud
}  // namespace autoloop
