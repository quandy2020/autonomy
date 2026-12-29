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
 * @file failure_pool.hpp
 * @brief Priority-indexed pool of failure, safety, and takeover episodes.
 */

#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <unordered_set>
#include <vector>

#include "common/base/status.hpp"

namespace autoloop {
namespace cloud {

struct FailureEntry {
    std::string episode_id;
    int32_t priority{0};  ///< 0=P0 highest severity.
    std::string failure_reason;
    std::string bt_node;
};

class FailurePool {
public:
    common::Status Init();

    common::Status Add(const FailureEntry& entry);
    std::vector<FailureEntry> TopK(size_t k) const;
    std::vector<FailureEntry> ByPriority(int32_t priority) const;
    size_t size() const;
    bool ok() const { return ok_; }

private:
    bool ok_{false};
    mutable std::mutex mu_;
    std::unordered_set<std::string> ids_;
    std::vector<FailureEntry> entries_;
};

}  // namespace cloud
}  // namespace autoloop
