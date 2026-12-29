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
 * @file dedup.hpp
 * @brief Episode content-hash and episode-id de-duplication with atomic persistence.
 */

#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <unordered_map>
#include <unordered_set>

#include "common/base/status.hpp"

namespace autoloop {
namespace cloud {

class Dedup {
public:
    /**
     * @brief Initialize in-memory dedup index.
     */
    common::Status Init();

    /**
     * @brief Initialize and load existing JSONL index from disk if present.
     */
    common::Status Init(const std::string& index_path);

    /**
     * @brief Return true if content_sha256 or episode_id has already been seen.
     */
    bool IsDuplicate(const std::string& content_sha256,
                     const std::string& episode_id = "") const;

    /**
     * @brief Record a new episode. Returns Error("duplicate") if already present.
     */
    common::Status Record(const std::string& episode_id,
                          const std::string& content_sha256);

    /**
     * @brief Atomically persist the dedup index to disk (no-op if no path set).
     */
    common::Status Save() const;

    size_t size() const;
    uint64_t duplicates_rejected() const;
    bool ok() const { return ok_; }

private:
    static std::string NormalizeHex(const std::string& s);

    bool ok_{false};
    std::string index_path_;
    mutable std::mutex mu_;
    std::unordered_map<std::string, std::string> hash_to_episode_;
    std::unordered_set<std::string> episode_ids_;
    uint64_t duplicates_rejected_{0};
};

}  // namespace cloud
}  // namespace autoloop
