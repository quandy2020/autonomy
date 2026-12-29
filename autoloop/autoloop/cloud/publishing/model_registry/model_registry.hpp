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
 * @file model_registry.hpp
 * @brief Persistent cloud model version registry with promotion and deprecation.
 */

#include <cstddef>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include "common/base/status.hpp"

namespace autoloop {
namespace cloud {

struct ModelRecord {
    std::string version;
    std::string artifact_path;
    std::string model_sha256;
    std::string dataset_id;
    std::string git_sha;
    std::string stage{"staging"};  ///< "staging" | "promoted" | "deprecated"
};

class ModelRegistry {
public:
    common::Status Init();
    common::Status Init(const std::string& registry_path);

    common::Status Register(const ModelRecord& record);
    common::Status Promote(const std::string& version);
    common::Status Deprecate(const std::string& version);
    std::optional<ModelRecord> Get(const std::string& version) const;
    std::optional<ModelRecord> LatestPromoted() const;
    common::Status Save() const;
    size_t size() const;
    bool ok() const { return ok_; }

private:
    bool ok_{false};
    std::string registry_path_;
    mutable std::mutex mu_;
    std::unordered_map<std::string, ModelRecord> models_;
    std::string latest_promoted_;
};

}  // namespace cloud
}  // namespace autoloop
