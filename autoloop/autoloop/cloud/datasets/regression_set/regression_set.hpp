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
 * @file regression_set.hpp
 * @brief Fixed-seed regression scene set and candidate regression gate evaluator.
 */

#include <cstddef>
#include <string>
#include <unordered_map>
#include <vector>

#include "common/base/status.hpp"

namespace autoloop {
namespace cloud {

struct RegressionScene {
    std::string scene_id;
    std::string seed;
    bool baseline_success{true};
};

struct RegressionReport {
    size_t total{0};
    size_t candidate_passed{0};
    size_t regressed{0};
    size_t improved{0};
    double pass_rate{0.0};
    double regression_rate{0.0};
    bool gate_passed{false};
};

class RegressionSet {
public:
    common::Status Init();

    common::Status AddScene(const RegressionScene& scene);
    void Lock() { locked_ = true; }
    bool locked() const { return locked_; }
    size_t size() const { return scenes_.size(); }

    /**
     * @brief Evaluate candidate outcomes (scene_id -> success) against baseline.
     */
    RegressionReport Evaluate(
        const std::unordered_map<std::string, bool>& candidate_outcomes,
        double max_regression_rate = 0.0) const;

    bool ok() const { return ok_; }

private:
    bool ok_{false};
    bool locked_{false};
    std::vector<RegressionScene> scenes_;
    std::unordered_map<std::string, size_t> index_;
};

}  // namespace cloud
}  // namespace autoloop
