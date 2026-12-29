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
 * @file replay_controller.cpp
 * @brief Deterministic batch replay controller for cloud simulation validation.
 */

#include "cloud/simulation/replay/replay_controller.hpp"

namespace autoloop {
namespace cloud {

common::Status ReplayController::Init() {
    ok_ = true;
    return common::Status::OK();
}

common::Status ReplayController::RunBatch(
    const std::vector<std::string>& scene_ids, const ExecutorFn& executor,
    ReplayBatchSummary* summary) const {
    if (!executor || summary == nullptr) {
        return common::Status::Error("null executor or summary");
    }
    *summary = ReplayBatchSummary{};
    summary->total = scene_ids.size();
    for (const auto& id : scene_ids) {
        if (id.empty()) {
            continue;
        }
        const bool pass = executor(id);
        summary->outcomes[id] = pass;
        if (pass) {
            ++summary->passed;
        } else {
            ++summary->failed;
        }
    }
    summary->pass_rate = summary->total == 0
                             ? 0.0
                             : static_cast<double>(summary->passed) /
                                   static_cast<double>(summary->total);
    return common::Status::OK();
}

}  // namespace cloud
}  // namespace autoloop
