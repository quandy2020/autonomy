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
 * @file log_ingestion.hpp
 * @brief Structured JSONL log ingestion and severity statistics.
 */

#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

#include "common/base/status.hpp"

namespace autoloop {
namespace cloud {

struct StructuredLogRecord {
    std::string level;
    std::string event_code;
    std::string episode_id;
    std::string message;
};

struct LogIngestStats {
    uint64_t total_lines{0};
    uint64_t parsed{0};
    uint64_t errors{0};
    uint64_t warnings{0};
    uint64_t malformed{0};
};

class LogIngestion {
public:
    common::Status Init();

    bool IngestLine(const std::string& line);
    common::Status IngestFile(const std::string& path);
    LogIngestStats Stats() const;
    std::vector<StructuredLogRecord> ErrorRecords() const;
    bool ok() const { return ok_; }

private:
    bool ok_{false};
    mutable std::mutex mu_;
    LogIngestStats stats_;
    std::vector<StructuredLogRecord> errors_;
};

}  // namespace cloud
}  // namespace autoloop
