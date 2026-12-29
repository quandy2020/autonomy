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
 * @file success_pool.hpp
 * @brief Stratified pool of admitted successful episodes for training.
 */

#include <cstddef>
#include <mutex>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "common/base/status.hpp"

namespace autoloop {
namespace cloud {

struct SuccessEntry {
    std::string episode_id;
    std::string scene_tag;
    std::string policy_version;
};

class SuccessPool {
public:
    common::Status Init();

    common::Status Add(const SuccessEntry& entry, size_t max_per_scene = 0);
    bool Contains(const std::string& episode_id) const;
    std::vector<SuccessEntry> List() const;
    size_t size() const;
    bool ok() const { return ok_; }

private:
    bool ok_{false};
    mutable std::mutex mu_;
    std::unordered_set<std::string> ids_;
    std::unordered_map<std::string, size_t> scene_counts_;
    std::vector<SuccessEntry> entries_;
};

}  // namespace cloud
}  // namespace autoloop
