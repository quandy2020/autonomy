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
 * @file dataset_builder.cpp
 * @brief Multi-episode LeRobot v2.1 dataset builder with deterministic lineage hash.
 */

#include "cloud/datasets/lerobot_builder/dataset_builder.hpp"

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <map>
#include <sstream>
#include <unordered_set>

#include "common/base/hash_util.hpp"
#include "common/base/json_util.hpp"
#include "common/base/path_util.hpp"

namespace autoloop {
namespace cloud {
namespace {

bool AtomicWrite(const std::string& path, const std::string& content) {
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

common::Status DatasetBuilder::Init() {
    ok_ = true;
    return common::Status::OK();
}

common::Status DatasetBuilder::Build(
    const std::string& dataset_id, const std::string& out_dir,
    const std::vector<DatasetEpisodeSpec>& episodes, double fps,
    DatasetBuildResult* result, const DatasetBalancePolicy& balance) {
    if (dataset_id.empty() || out_dir.empty() ||
        episodes.size() < std::max<size_t>(1, balance.min_episodes)) {
        return common::Status::Error("invalid dataset build args");
    }
    std::unordered_set<std::string> seen;
    std::map<std::string, size_t> robot_counts;
    std::map<std::string, size_t> task_counts;
    std::vector<DatasetEpisodeSpec> sorted = episodes;
    for (const auto& ep : sorted) {
        if (!ep.admitted) {
            return common::Status::Error("unadmitted episode: " +
                                         ep.episode_id);
        }
        if (ep.episode_id.empty() || ep.robot_id.empty() ||
            ep.content_sha256.empty()) {
            return common::Status::Error("missing provenance");
        }
        if (!seen.insert(ep.episode_id).second) {
            return common::Status::Error("duplicate episode: " + ep.episode_id);
        }
        ++robot_counts[ep.robot_id];
        ++task_counts[ep.task.empty() ? "navigate" : ep.task];
    }
    const double total = static_cast<double>(sorted.size());
    if (balance.max_single_robot_share > 0.0 &&
        balance.max_single_robot_share < 1.0) {
        for (const auto& [rid, cnt] : robot_counts) {
            if (static_cast<double>(cnt) / total >
                balance.max_single_robot_share) {
                return common::Status::Error("robot distribution skew: " + rid);
            }
        }
    }
    if (balance.max_single_task_share > 0.0 &&
        balance.max_single_task_share < 1.0) {
        for (const auto& [t, cnt] : task_counts) {
            if (static_cast<double>(cnt) / total >
                balance.max_single_task_share) {
                return common::Status::Error("task distribution skew: " + t);
            }
        }
    }
    std::sort(sorted.begin(), sorted.end(),
              [](const DatasetEpisodeSpec& a, const DatasetEpisodeSpec& b) {
                  return a.episode_id < b.episode_id;
              });

    const std::string meta_dir = common::JoinPath(out_dir, "meta");
    if (!common::EnsureDirectory(meta_dir)) {
        return common::Status::Error("mkdir meta");
    }

    uint64_t total_frames = 0;
    std::ostringstream hash_input;
    std::ostringstream eps_jsonl;
    std::map<std::string, int> task_ids;
    for (size_t i = 0; i < sorted.size(); ++i) {
        const auto& ep = sorted[i];
        total_frames += ep.frames;
        hash_input << ep.episode_id << ':' << ep.content_sha256 << '\n';
        const std::string task = ep.task.empty() ? "navigate" : ep.task;
        if (task_ids.find(task) == task_ids.end()) {
            task_ids[task] = static_cast<int>(task_ids.size());
        }
        eps_jsonl << "{\"episode_index\":" << i
                  << ",\"episode_id\":" << common::JsonString(ep.episode_id)
                  << ",\"robot_id\":" << common::JsonString(ep.robot_id)
                  << ",\"content_sha256\":"
                  << common::JsonString(ep.content_sha256)
                  << ",\"length\":" << ep.frames
                  << ",\"tasks\":[" << common::JsonString(task) << "]}\n";

        // Materialize per-episode data/ & videos/ into assembled dataset when source_lerobot_dir is set.
        if (!ep.source_lerobot_dir.empty()) {
            char ep_name[32];
            std::snprintf(ep_name, sizeof(ep_name), "episode_%06zu", i);
            auto CopyChunkFile = [&](const std::string& ext) -> common::Status {
                const std::string src_f = common::JoinPath(
                    ep.source_lerobot_dir,
                    "data/chunk-000/episode_000000" + ext);
                if (!common::PathExists(src_f)) {
                    return common::Status::OK();
                }
                const std::string dst_chunk =
                    common::JoinPath(out_dir, "data/chunk-000");
                if (!common::EnsureDirectory(dst_chunk)) {
                    return common::Status::Error("mkdir dataset data chunk");
                }
                const std::string dst_f =
                    common::JoinPath(dst_chunk, std::string(ep_name) + ext);
                const std::string tmp_f = dst_f + ".tmp";
                if (!common::CopyFile(src_f, tmp_f)) {
                    return common::Status::Error("copy episode " + ext);
                }
                std::error_code ec;
                std::filesystem::rename(tmp_f, dst_f, ec);
                if (ec) {
                    std::filesystem::remove(tmp_f, ec);
                    return common::Status::Error("rename episode " + ext);
                }
                return common::Status::OK();
            };
            if (auto st = CopyChunkFile(".jsonl"); !st.ok()) return st;
            if (auto st = CopyChunkFile(".parquet"); !st.ok()) return st;
            const std::string src_vid_root =
                common::JoinPath(ep.source_lerobot_dir, "videos/chunk-000");
            std::error_code vec;
            if (std::filesystem::is_directory(src_vid_root, vec)) {
                for (const auto& feat_dir :
                     std::filesystem::directory_iterator(src_vid_root, vec)) {
                    if (!feat_dir.is_directory()) continue;
                    const auto src_mp4 =
                        feat_dir.path() / "episode_000000.mp4";
                    if (!std::filesystem::is_regular_file(src_mp4, vec)) {
                        continue;
                    }
                    const std::string dst_feat_dir = common::JoinPath(
                        common::JoinPath(out_dir, "videos/chunk-000"),
                        feat_dir.path().filename().string());
                    if (!common::EnsureDirectory(dst_feat_dir)) {
                        return common::Status::Error("mkdir dataset video dir");
                    }
                    const std::string dst_mp4 = common::JoinPath(
                        dst_feat_dir, std::string(ep_name) + ".mp4");
                    const std::string tmp_mp4 = dst_mp4 + ".tmp";
                    if (!common::CopyFile(src_mp4.string(), tmp_mp4)) {
                        return common::Status::Error("copy episode mp4");
                    }
                    std::filesystem::rename(tmp_mp4, dst_mp4, vec);
                    if (vec) {
                        std::filesystem::remove(tmp_mp4, vec);
                        return common::Status::Error("rename episode mp4");
                    }
                }
            }
        }
    }
    const std::string ds_sha = common::Sha256Hex(hash_input.str());

    std::ostringstream tasks_jsonl;
    for (const auto& [task, idx] : task_ids) {
        tasks_jsonl << "{\"task_index\":" << idx
                    << ",\"task\":" << common::JsonString(task) << "}\n";
    }

    std::ostringstream info;
    info << "{\n"
         << "  \"codebase_version\": \"v2.1\",\n"
         << "  \"dataset_id\": " << common::JsonString(dataset_id) << ",\n"
         << "  \"dataset_sha256\": " << common::JsonString(ds_sha) << ",\n"
         << "  \"fps\": " << (fps > 0.0 ? fps : 10.0) << ",\n"
         << "  \"total_episodes\": " << sorted.size() << ",\n"
         << "  \"total_frames\": " << total_frames << "\n"
         << "}\n";

    std::ostringstream lineage;
    lineage << common::JsonObject({
                   {"dataset_id", dataset_id},
                   {"dataset_sha256", ds_sha},
                   {"total_episodes", std::to_string(sorted.size())},
                   {"total_frames", std::to_string(total_frames)},
                   {"unique_robots", std::to_string(robot_counts.size())},
                   {"unique_tasks", std::to_string(task_counts.size())},
               })
            << '\n';

    if (!AtomicWrite(common::JoinPath(meta_dir, "episodes.jsonl"),
                     eps_jsonl.str()) ||
        !AtomicWrite(common::JoinPath(meta_dir, "tasks.jsonl"),
                     tasks_jsonl.str()) ||
        !AtomicWrite(common::JoinPath(meta_dir, "info.json"), info.str()) ||
        !AtomicWrite(common::JoinPath(meta_dir, "lineage.json"),
                     lineage.str())) {
        return common::Status::Error("write dataset meta");
    }

    if (result != nullptr) {
        result->dataset_id = dataset_id;
        result->dataset_sha256 = ds_sha;
        result->total_episodes = sorted.size();
        result->total_frames = total_frames;
        result->unique_robots = robot_counts.size();
        result->unique_tasks = task_counts.size();
    }
    ok_ = true;
    return common::Status::OK();
}

}  // namespace cloud
}  // namespace autoloop
