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
 * @file dataset_builder.hpp
 * @brief Multi-episode LeRobot v2.1 dataset builder with deterministic lineage hash.
 */

#include <cstdint>
#include <string>
#include <vector>

#include "common/base/status.hpp"

namespace autoloop {
namespace cloud {

struct DatasetEpisodeSpec {
    std::string episode_id;
    std::string robot_id;
    std::string content_sha256;
    uint64_t frames{0};
    std::string task{"navigate"};
    bool admitted{false};
    std::string source_lerobot_dir;  ///< Optional per-episode LeRobot dir to materialize data/ & videos/.
};

struct DatasetBalancePolicy {
    size_t min_episodes{1};
    double max_single_robot_share{1.0};  ///< (0, 1]; e.g. 0.7 prevents single-robot skew.
    double max_single_task_share{1.0};   ///< (0, 1]; e.g. 0.8 prevents single-task collapse.
};

struct DatasetBuildResult {
    std::string dataset_id;
    std::string dataset_sha256;
    uint64_t total_episodes{0};
    uint64_t total_frames{0};
    size_t unique_robots{0};
    size_t unique_tasks{0};
};

class DatasetBuilder {
public:
    common::Status Init();

    /**
     * @brief Build a multi-episode LeRobot v2.1 manifest and lineage file atomically.
     * Rejects any unadmitted episode, missing provenance, or distribution skew breach.
     */
    common::Status Build(const std::string& dataset_id,
                         const std::string& out_dir,
                         const std::vector<DatasetEpisodeSpec>& episodes,
                         double fps = 10.0,
                         DatasetBuildResult* result = nullptr,
                         const DatasetBalancePolicy& balance = {});

    bool ok() const { return ok_; }

private:
    bool ok_{false};
};

}  // namespace cloud
}  // namespace autoloop
