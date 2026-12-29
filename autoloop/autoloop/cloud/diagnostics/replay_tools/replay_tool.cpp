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
 * @file replay_tool.cpp
 * @brief Cloud replay comparison over multi-dimensional numeric action trajectories.
 */

#include "cloud/diagnostics/replay_tools/replay_tool.hpp"

#include <algorithm>
#include <cmath>

namespace autoloop {
namespace cloud {

common::Status ReplayTool::Init() {
    ok_ = true;
    return common::Status::OK();
}

ActionCompareResult ReplayTool::CompareTrajectories(
    const std::vector<std::vector<double>>& recorded,
    const std::vector<std::vector<double>>& replayed, double tolerance,
    double min_match_rate) const {
    ActionCompareResult res;
    if (recorded.empty() && replayed.empty()) {
        res.bit_exact = true;
        res.match_rate = 1.0;
        res.valid = true;
        return res;
    }
    if (recorded.empty() || replayed.empty()) {
        return res;
    }
    const size_t n = std::min(recorded.size(), replayed.size());
    size_t matched = 0;
    bool exact = (recorded.size() == replayed.size());
    for (size_t i = 0; i < n; ++i) {
        const auto& a = recorded[i];
        const auto& b = replayed[i];
        if (a.size() != b.size()) {
            exact = false;
            continue;
        }
        bool row_ok = true;
        for (size_t d = 0; d < a.size(); ++d) {
            if (!std::isfinite(a[d]) || !std::isfinite(b[d])) {
                row_ok = false;
                exact = false;
                continue;
            }
            const double err = std::fabs(a[d] - b[d]);
            res.max_abs_error = std::max(res.max_abs_error, err);
            if (err > 0.0) {
                exact = false;
            }
            if (err > tolerance) {
                row_ok = false;
            }
        }
        if (row_ok) {
            ++matched;
        }
    }
    const size_t denom = std::max(recorded.size(), replayed.size());
    res.bit_exact = exact;
    res.match_rate =
        static_cast<double>(matched) / static_cast<double>(denom);
    res.valid = res.match_rate >= min_match_rate;
    return res;
}

}  // namespace cloud
}  // namespace autoloop
