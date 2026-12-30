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
 * @file record_parser.cpp
 * @brief Episode MCAP parser accepting SnapshotWriter dirs, recorder dirs, or direct .mcap paths.
 */

#include "cloud/ingestion/record_parser/record_parser.hpp"

#include <algorithm>
#include <filesystem>

#include "cloud/ingestion/record_parser/mcap_chunk_reader.hpp"
#include "common/base/path_util.hpp"

namespace autoloop {
namespace cloud {
namespace {

std::string ResolveMcapPath(const std::string& episode_path) {
    namespace fs = std::filesystem;
    std::error_code ec;
    if (fs::is_regular_file(episode_path, ec)) {
        return episode_path;
    }
    const std::string snap = common::JoinPath(episode_path, "snapshot.mcap");
    if (common::PathExists(snap)) {
        return snap;
    }
    if (!fs::is_directory(episode_path, ec)) {
        return {};
    }
    std::vector<std::string> mcaps;
    for (const auto& entry : fs::directory_iterator(episode_path, ec)) {
        if (entry.is_regular_file() && entry.path().extension() == ".mcap") {
            mcaps.push_back(entry.path().string());
        }
    }
    if (mcaps.size() == 1U) {
        return mcaps.front();
    }
    return {};
}

}  // namespace

common::Status RecordParser::Parse(const std::string& episode_dir,
                                   std::vector<robot::Sample>* samples) {
    if (samples == nullptr || episode_dir.empty()) {
        return common::Status::Error("null");
    }
    samples->clear();
    const std::string mcap = ResolveMcapPath(episode_dir);
    if (mcap.empty() || !ReadMcapSamples(mcap, samples)) {
        return common::Status::Error("mcap");
    }
    std::stable_sort(samples->begin(), samples->end(),
                     [](const robot::Sample& a, const robot::Sample& b) {
                         return a.clock.mono_ns() < b.clock.mono_ns();
                     });
    return common::Status::OK();
}

}  // namespace cloud
}  // namespace autoloop
