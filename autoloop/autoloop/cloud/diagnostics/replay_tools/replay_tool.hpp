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
 * @file replay_tool.hpp
 * @brief Cloud replay comparison over multi-dimensional numeric action trajectories.
 */

#include <string>
#include <vector>

#include "common/base/status.hpp"

namespace autoloop {
namespace cloud {

struct ActionCompareResult {
    bool bit_exact{false};
    double match_rate{0.0};
    double max_abs_error{0.0};
    bool valid{false};
};

class ReplayTool {
public:
    common::Status Init();

    ActionCompareResult CompareTrajectories(
        const std::vector<std::vector<double>>& recorded,
        const std::vector<std::vector<double>>& replayed,
        double tolerance = 1e-3, double min_match_rate = 0.95) const;

    bool ok() const { return ok_; }

private:
    bool ok_{false};
};

}  // namespace cloud
}  // namespace autoloop
