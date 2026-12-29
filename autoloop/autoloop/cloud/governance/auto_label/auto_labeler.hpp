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
 * @file auto_labeler.hpp
 * @brief Rule-based episode auto-labeling and pool routing.
 */

#include <string>
#include <vector>

#include "common/base/status.hpp"
#include "common/proto/version_tuple.pb.h"

namespace autoloop {
namespace cloud {

struct AutoLabelResult {
    std::string episode_id;
    std::string pool;  ///< "diagnostics" | "failure_pool" | "success_pool"
    std::vector<std::string> tags;
    bool needs_human_review{false};
    bool trainable{false};
};

class AutoLabeler {
public:
    common::Status Init();

    AutoLabelResult Label(const common::EpisodeSidecar& sidecar) const;

    bool ok() const { return ok_; }

private:
    bool ok_{false};
};

}  // namespace cloud
}  // namespace autoloop
