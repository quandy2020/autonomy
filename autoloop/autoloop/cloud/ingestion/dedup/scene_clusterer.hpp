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
 * @file scene_clusterer.hpp
 * @brief Cluster episodes by environment, scene tag, and priority with stratified quotas.
 */

#include <cstddef>
#include <cstdint>
#include <map>
#include <mutex>
#include <string>
#include <vector>

#include "common/base/status.hpp"

namespace autoloop {
namespace cloud {

struct SceneSample {
    std::string episode_id;
    std::string env_version;
    std::string scene_tag;
    int32_t priority{3};  ///< 0=P0 (always admitted), 1=P1, 2=P2, 3=P3.
};

class SceneClusterer {
public:
    /**
     * @brief Initialize the cloud unit.
     */
    common::Status Init();

    /**
     * @brief Deterministic cluster key for a scene sample.
     */
    std::string ClusterKey(const SceneSample& sample) const;

    /**
     * @brief Admit an episode into its cluster; P0 bypasses quota caps.
     * @param [in] max_per_cluster: 0 means unlimited.
     * @return True if admitted, false if cluster quota reached or invalid id.
     */
    bool Admit(const SceneSample& sample, size_t max_per_cluster = 0);

    std::map<std::string, std::vector<std::string>> Clusters() const;
    size_t ClusterCount() const;
    size_t TotalAdmitted() const;
    bool ok() const { return ok_; }

private:
    bool ok_{false};
    mutable std::mutex mu_;
    std::map<std::string, std::vector<std::string>> clusters_;
};

}  // namespace cloud
}  // namespace autoloop
