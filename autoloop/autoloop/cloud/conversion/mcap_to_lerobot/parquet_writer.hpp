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
 * @file parquet_writer.hpp
 * @brief LeRobot v2.1 episode frame writer emitting numeric tensors + provenance atomically.
 */

#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "common/base/status.hpp"

namespace autoloop {
namespace cloud {

struct LeRobotFrame {
    int64_t frame_index{0};
    int64_t episode_index{0};
    double timestamp_sec{0.0};
    std::string episode_id;
    std::string robot_id;
    std::string content_sha256;
    std::map<std::string, std::string> features;
    std::map<std::string, std::vector<double>> numeric_features;
};

class ParquetWriter {
public:
    common::Status Init();

    /**
     * @brief Write LeRobot v2.1 meta/ and data/chunk-000/ atomically.
     */
    common::Status WriteEpisode(const std::string& out_dir,
                                const std::string& episode_id,
                                const std::string& robot_id,
                                const std::string& content_sha256, double fps,
                                const std::vector<LeRobotFrame>& frames);

    bool ok() const { return ok_; }

private:
    bool ok_{false};
};

}  // namespace cloud
}  // namespace autoloop
