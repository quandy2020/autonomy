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
 * @file regression_runner.cpp
 * @brief Batch regression evaluator for cloud CI gates.
 */

#include "cloud/diagnostics/regression_runner/regression_runner.hpp"

namespace autoloop {
namespace cloud {

common::Status RegressionRunner::Init() {
    ok_ = true;
    return common::Status::OK();
}

RegressionRunSummary RegressionRunner::Run(
    const std::vector<RegressionCase>& cases,
    double max_regression_rate) const {
    RegressionRunSummary s;
    s.total = cases.size();
    if (cases.empty()) {
        s.passed = false;
        return s;
    }
    size_t baseline_ok = 0;
    for (const auto& c : cases) {
        if (c.baseline_success) {
            ++baseline_ok;
            if (!c.candidate_success) {
                ++s.regressed;
            }
        } else if (c.candidate_success) {
            ++s.improved;
        }
    }
    s.regression_rate =
        baseline_ok == 0
            ? 0.0
            : static_cast<double>(s.regressed) / static_cast<double>(baseline_ok);
    const double limit = max_regression_rate < 0.0 ? 0.0 : max_regression_rate;
    s.passed = s.regression_rate <= limit;
    return s;
}

}  // namespace cloud
}  // namespace autoloop
