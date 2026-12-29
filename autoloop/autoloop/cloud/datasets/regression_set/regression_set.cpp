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
 * @file regression_set.cpp
 * @brief Fixed-seed regression scene set and candidate regression gate evaluator.
 */

#include "cloud/datasets/regression_set/regression_set.hpp"

namespace autoloop {
namespace cloud {

common::Status RegressionSet::Init() {
    ok_ = true;
    return common::Status::OK();
}

common::Status RegressionSet::AddScene(const RegressionScene& scene) {
    if (locked_) {
        return common::Status::Error("regression set locked");
    }
    if (scene.scene_id.empty() || scene.seed.empty()) {
        return common::Status::Error("missing scene_id or seed");
    }
    if (index_.count(scene.scene_id) > 0) {
        return common::Status::Error("duplicate scene_id");
    }
    index_[scene.scene_id] = scenes_.size();
    scenes_.push_back(scene);
    ok_ = true;
    return common::Status::OK();
}

RegressionReport RegressionSet::Evaluate(
    const std::unordered_map<std::string, bool>& candidate_outcomes,
    double max_regression_rate) const {
    RegressionReport r;
    r.total = scenes_.size();
    if (scenes_.empty()) {
        r.gate_passed = false;
        return r;
    }
    size_t baseline_ok = 0;
    for (const auto& s : scenes_) {
        auto it = candidate_outcomes.find(s.scene_id);
        const bool cand_ok = (it != candidate_outcomes.end()) && it->second;
        if (cand_ok) {
            ++r.candidate_passed;
        }
        if (s.baseline_success) {
            ++baseline_ok;
            if (!cand_ok) {
                ++r.regressed;
            }
        } else if (cand_ok) {
            ++r.improved;
        }
    }
    r.pass_rate = static_cast<double>(r.candidate_passed) /
                  static_cast<double>(r.total);
    r.regression_rate =
        baseline_ok == 0
            ? 0.0
            : static_cast<double>(r.regressed) / static_cast<double>(baseline_ok);
    const double limit = max_regression_rate < 0.0 ? 0.0 : max_regression_rate;
    r.gate_passed = (r.regression_rate <= limit);
    return r;
}

}  // namespace cloud
}  // namespace autoloop
