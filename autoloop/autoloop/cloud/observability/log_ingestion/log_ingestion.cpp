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
 * @file log_ingestion.cpp
 * @brief Structured JSONL log ingestion and severity statistics.
 */

#include "cloud/observability/log_ingestion/log_ingestion.hpp"

#include <sstream>

#include "common/base/json_util.hpp"
#include "common/base/path_util.hpp"

namespace autoloop {
namespace cloud {

common::Status LogIngestion::Init() {
    std::lock_guard<std::mutex> lock(mu_);
    ok_ = true;
    return common::Status::OK();
}

bool LogIngestion::IngestLine(const std::string& line) {
    std::lock_guard<std::mutex> lock(mu_);
    ++stats_.total_lines;
    StructuredLogRecord rec;
    if (!common::JsonGetString(line, "level", &rec.level)) {
        ++stats_.malformed;
        return false;
    }
    common::JsonGetString(line, "event_code", &rec.event_code);
    common::JsonGetString(line, "episode_id", &rec.episode_id);
    common::JsonGetString(line, "message", &rec.message);
    ++stats_.parsed;
    if (rec.level == "ERROR" || rec.level == "FATAL") {
        ++stats_.errors;
        if (errors_.size() < 1024) {
            errors_.push_back(std::move(rec));
        }
    } else if (rec.level == "WARN" || rec.level == "WARNING") {
        ++stats_.warnings;
    }
    ok_ = true;
    return true;
}

common::Status LogIngestion::IngestFile(const std::string& path) {
    std::string content;
    if (!common::ReadFile(path, &content)) {
        return common::Status::Error("read log file");
    }
    std::istringstream in(content);
    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty()) {
            IngestLine(line);
        }
    }
    return common::Status::OK();
}

LogIngestStats LogIngestion::Stats() const {
    std::lock_guard<std::mutex> lock(mu_);
    return stats_;
}

std::vector<StructuredLogRecord> LogIngestion::ErrorRecords() const {
    std::lock_guard<std::mutex> lock(mu_);
    return errors_;
}

}  // namespace cloud
}  // namespace autoloop
