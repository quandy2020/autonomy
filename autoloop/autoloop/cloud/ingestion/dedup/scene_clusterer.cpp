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
 * @file scene_clusterer.cpp
 * @brief Cluster episodes by environment, scene tag, and priority with stratified quotas.
 */

#include "cloud/ingestion/dedup/scene_clusterer.hpp"

#include <algorithm>
#include <cctype>
#include <sstream>

namespace autoloop {
namespace cloud {
namespace {

std::string NormalizeToken(const std::string& s, const std::string& fallback) {
    std::string out;
    for (unsigned char c : s) {
        if (!std::isspace(c)) {
            out.push_back(static_cast<char>(std::tolower(c)));
        }
    }
    return out.empty() ? fallback : out;
}

}  // namespace

common::Status SceneClusterer::Init() {
    std::lock_guard<std::mutex> lock(mu_);
    ok_ = true;
    return common::Status::OK();
}

std::string SceneClusterer::ClusterKey(const SceneSample& sample) const {
    std::ostringstream oss;
    oss << NormalizeToken(sample.env_version, "unknown_env") << "|"
        << NormalizeToken(sample.scene_tag, "default_scene") << "|p"
        << std::clamp<int32_t>(sample.priority, 0, 3);
    return oss.str();
}

bool SceneClusterer::Admit(const SceneSample& sample, size_t max_per_cluster) {
    if (sample.episode_id.empty()) {
        return false;
    }
    std::lock_guard<std::mutex> lock(mu_);
    const std::string key = ClusterKey(sample);
    auto& bucket = clusters_[key];
    if (std::find(bucket.begin(), bucket.end(), sample.episode_id) !=
        bucket.end()) {
        return false;
    }
    // P0 (failure / safety) episodes are never dropped by cluster quotas.
    if (sample.priority != 0 && max_per_cluster > 0 &&
        bucket.size() >= max_per_cluster) {
        return false;
    }
    bucket.push_back(sample.episode_id);
    ok_ = true;
    return true;
}

std::map<std::string, std::vector<std::string>> SceneClusterer::Clusters() const {
    std::lock_guard<std::mutex> lock(mu_);
    return clusters_;
}

size_t SceneClusterer::ClusterCount() const {
    std::lock_guard<std::mutex> lock(mu_);
    return clusters_.size();
}

size_t SceneClusterer::TotalAdmitted() const {
    std::lock_guard<std::mutex> lock(mu_);
    size_t n = 0;
    for (const auto& [_, v] : clusters_) {
        n += v.size();
    }
    return n;
}

}  // namespace cloud
}  // namespace autoloop
