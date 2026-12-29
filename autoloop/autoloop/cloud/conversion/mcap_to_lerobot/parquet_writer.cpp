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
 * @file parquet_writer.cpp
 * @brief LeRobot v2.1 episode frame writer emitting numeric state/action tensors + provenance.
 */

#include "cloud/conversion/mcap_to_lerobot/parquet_writer.hpp"

#include <cmath>
#include <filesystem>
#include <iomanip>
#include <sstream>

#include "cloud/conversion/mcap_to_lerobot/lerobot_layout.hpp"
#include "common/base/json_util.hpp"
#include "common/base/path_util.hpp"

namespace autoloop {
namespace cloud {
namespace {

bool AtomicWriteFile(const std::string& path, const std::string& content) {
    const std::string tmp = path + ".tmp";
    if (!common::WriteFile(tmp, content)) {
        return false;
    }
    std::error_code ec;
    std::filesystem::rename(tmp, path, ec);
    if (ec) {
        std::filesystem::remove(tmp, ec);
        return false;
    }
    return true;
}

}  // namespace

common::Status ParquetWriter::Init() {
    ok_ = true;
    return common::Status::OK();
}

common::Status ParquetWriter::WriteEpisode(
    const std::string& out_dir, const std::string& episode_id,
    const std::string& robot_id, const std::string& content_sha256, double fps,
    const std::vector<LeRobotFrame>& frames) {
    if (out_dir.empty() || episode_id.empty() || robot_id.empty() ||
        content_sha256.empty()) {
        return common::Status::Error("missing provenance or out_dir");
    }
    const std::string meta_dir = LeRobotMetaDir(out_dir);
    const std::string chunk_dir =
        common::JoinPath(LeRobotDataDir(out_dir), "chunk-000");
    if (!common::EnsureDirectory(meta_dir) ||
        !common::EnsureDirectory(chunk_dir)) {
        return common::Status::Error("mkdir lerobot dirs");
    }

    const double effective_fps = fps > 0.0 ? fps : 10.0;
    std::ostringstream info;
    info << "{\n"
         << "  \"codebase_version\": \"v2.1\",\n"
         << "  \"robot_type\": \"autonomy\",\n"
         << "  \"episode_id\": " << common::JsonString(episode_id) << ",\n"
         << "  \"robot_id\": " << common::JsonString(robot_id) << ",\n"
         << "  \"content_sha256\": " << common::JsonString(content_sha256)
         << ",\n"
         << "  \"fps\": " << effective_fps << ",\n"
         << "  \"total_episodes\": 1,\n"
         << "  \"total_frames\": " << frames.size() << ",\n"
         << "  \"features\": {\n"
         << "    \"observation.state\": {\"dtype\": \"float32\", \"shape\": [5]},\n"
         << "    \"action\": {\"dtype\": \"float32\", \"shape\": [2]}\n"
         << "  }\n"
         << "}\n";
    if (!AtomicWriteFile(common::JoinPath(meta_dir, "info.json"), info.str())) {
        return common::Status::Error("write info.json");
    }

    std::ostringstream ep;
    ep << "{\"episode_index\":0,\"episode_id\":"
       << common::JsonString(episode_id)
       << ",\"robot_id\":" << common::JsonString(robot_id)
       << ",\"content_sha256\":" << common::JsonString(content_sha256)
       << ",\"length\":" << frames.size() << ",\"tasks\":[\"navigate\"]}\n";
    if (!AtomicWriteFile(common::JoinPath(meta_dir, "episodes.jsonl"),
                         ep.str())) {
        return common::Status::Error("write episodes.jsonl");
    }
    if (!AtomicWriteFile(common::JoinPath(meta_dir, "tasks.jsonl"),
                         "{\"task_index\":0,\"task\":\"navigate\"}\n")) {
        return common::Status::Error("write tasks.jsonl");
    }

    std::ostringstream rows;
    rows << std::setprecision(9);
    for (size_t i = 0; i < frames.size(); ++i) {
        const auto& f = frames[i];
        rows << "{\"frame_index\":" << f.frame_index
             << ",\"episode_index\":" << f.episode_index
             << ",\"index\":" << i
             << ",\"task_index\":0"
             << ",\"timestamp\":" << f.timestamp_sec
             << ",\"next.done\":" << (i + 1 == frames.size() ? "true" : "false")
             << ",\"episode_id\":" << common::JsonString(episode_id)
             << ",\"robot_id\":" << common::JsonString(robot_id)
             << ",\"content_sha256\":" << common::JsonString(content_sha256);
        for (const auto& [k, vec] : f.numeric_features) {
            rows << "," << common::JsonString(k) << ":[";
            for (size_t j = 0; j < vec.size(); ++j) {
                if (j > 0) rows << ",";
                const double val = std::isfinite(vec[j]) ? vec[j] : 0.0;
                rows << val;
            }
            rows << "]";
        }
        for (const auto& [k, v] : f.features) {
            rows << "," << common::JsonString(k) << ":"
                 << common::JsonString(v);
        }
        rows << "}\n";
    }
    if (!AtomicWriteFile(common::JoinPath(chunk_dir, "episode_000000.jsonl"),
                         rows.str())) {
        return common::Status::Error("write episode jsonl");
    }
    ok_ = true;
    return common::Status::OK();
}

}  // namespace cloud
}  // namespace autoloop
