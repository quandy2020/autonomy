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
 * @file failure_pool.cpp
 * @brief Priority-indexed pool of failure, safety, and takeover episodes.
 */

#include "cloud/governance/failure_pool/failure_pool.hpp"

#include <algorithm>

namespace autoloop {
namespace cloud {

common::Status FailurePool::Init() {
    std::lock_guard<std::mutex> lock(mu_);
    ok_ = true;
    return common::Status::OK();
}

common::Status FailurePool::Add(const FailureEntry& entry) {
    if (entry.episode_id.empty()) {
        return common::Status::Error("empty episode_id");
    }
    std::lock_guard<std::mutex> lock(mu_);
    if (!ids_.insert(entry.episode_id).second) {
        return common::Status::Error("duplicate");
    }
    entries_.push_back(entry);
    ok_ = true;
    return common::Status::OK();
}

std::vector<FailureEntry> FailurePool::TopK(size_t k) const {
    std::lock_guard<std::mutex> lock(mu_);
    std::vector<FailureEntry> sorted = entries_;
    std::stable_sort(sorted.begin(), sorted.end(),
                     [](const FailureEntry& a, const FailureEntry& b) {
                         return a.priority < b.priority;
                     });
    if (sorted.size() > k) {
        sorted.resize(k);
    }
    return sorted;
}

std::vector<FailureEntry> FailurePool::ByPriority(int32_t priority) const {
    std::lock_guard<std::mutex> lock(mu_);
    std::vector<FailureEntry> out;
    for (const auto& e : entries_) {
        if (e.priority == priority) {
            out.push_back(e);
        }
    }
    return out;
}

size_t FailurePool::size() const {
    std::lock_guard<std::mutex> lock(mu_);
    return entries_.size();
}

}  // namespace cloud
}  // namespace autoloop
