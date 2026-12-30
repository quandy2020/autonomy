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
 * @file metadata_store.hpp
 * @brief Persistent episode metadata index: PostgreSQL (libpq), SQLite3 WAL, or atomic JSONL.
 */

#include <cstddef>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include "common/base/status.hpp"
#include "common/proto/version_tuple.pb.h"

namespace autoloop {
namespace cloud {

struct EpisodeMetaRecord {
    std::string episode_id;
    std::string robot_id;
    std::string policy_version;
    std::string env_version;
    std::string git_sha;
    std::string seed;
    std::string content_sha256;
    int32_t priority{0};
    bool admitted{false};
};

class MetadataStore {
public:
    MetadataStore() = default;
    ~MetadataStore();

    common::Status Init();
    common::Status Init(const std::string& store_path);

    common::Status Put(const common::EpisodeSidecar& sidecar);
    common::Status PutRecord(const EpisodeMetaRecord& record);
    std::optional<EpisodeMetaRecord> Get(const std::string& episode_id) const;
    std::vector<EpisodeMetaRecord> QueryAdmitted() const;
    std::vector<EpisodeMetaRecord> QueryByPolicy(
        const std::string& policy_version) const;
    common::Status Save() const;
    size_t size() const;

    bool using_sqlite() const { return db_ != nullptr; }
    bool using_postgres() const { return pg_ != nullptr; }
    static bool PostgresAvailable();
    bool ok() const { return ok_; }

private:
    void CloseDbLocked();

    bool ok_{false};
    std::string store_path_;
    void* db_{nullptr};  ///< sqlite3* when store_path ends with .db/.sqlite.
    void* pg_{nullptr};  ///< PGconn* when store_path starts with postgres(ql)://.
    mutable std::mutex mu_;
    std::unordered_map<std::string, EpisodeMetaRecord> records_;
};

}  // namespace cloud
}  // namespace autoloop
