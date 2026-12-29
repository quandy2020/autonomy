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
 * @file replay_controller.hpp
 * @brief Deterministic batch replay controller for cloud simulation validation.
 */

#include <cstddef>
#include <functional>
#include <string>
#include <unordered_map>
#include <vector>

#include "common/base/status.hpp"

namespace autoloop {
namespace cloud {

struct ReplayBatchSummary {
    size_t total{0};
    size_t passed{0};
    size_t failed{0};
    double pass_rate{0.0};
    std::unordered_map<std::string, bool> outcomes;
};

class ReplayController {
public:
    using ExecutorFn = std::function<bool(const std::string& scene_id)>;

    common::Status Init();

    common::Status RunBatch(const std::vector<std::string>& scene_ids,
                            const ExecutorFn& executor,
                            ReplayBatchSummary* summary) const;

    bool ok() const { return ok_; }

private:
    bool ok_{false};
};

}  // namespace cloud
}  // namespace autoloop
