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
 * @file clock_alignment.cpp
 * @brief DualClock monotonic verification and nearest-neighbor stream alignment.
 */

#include "cloud/conversion/mcap_to_lerobot/clock_alignment.hpp"

#include <cstdlib>

namespace autoloop {
namespace cloud {

common::Status ClockAlignment::Init() {
    ok_ = true;
    return common::Status::OK();
}

bool ClockAlignment::IsMonotonic(const std::vector<int64_t>& timestamps_ns) {
    for (size_t i = 1; i < timestamps_ns.size(); ++i) {
        if (timestamps_ns[i] < timestamps_ns[i - 1]) {
            return false;
        }
    }
    return true;
}

std::vector<int64_t> ClockAlignment::AlignNearest(
    const std::vector<int64_t>& ref_times_ns,
    const std::vector<int64_t>& aux_times_ns, int64_t max_skew_ns) {
    std::vector<int64_t> out(ref_times_ns.size(), -1);
    if (ref_times_ns.empty() || aux_times_ns.empty()) {
        return out;
    }
    size_t j = 0;
    for (size_t i = 0; i < ref_times_ns.size(); ++i) {
        const int64_t target = ref_times_ns[i];
        while (j + 1 < aux_times_ns.size() &&
               std::llabs(aux_times_ns[j + 1] - target) <=
                   std::llabs(aux_times_ns[j] - target)) {
            ++j;
        }
        const int64_t skew = std::llabs(aux_times_ns[j] - target);
        if (max_skew_ns <= 0 || skew <= max_skew_ns) {
            out[i] = static_cast<int64_t>(j);
        }
    }
    return out;
}

std::vector<int64_t> ClockAlignment::AlignCausal(
    const std::vector<int64_t>& ref_times_ns,
    const std::vector<int64_t>& aux_times_ns, int64_t max_staleness_ns) {
    std::vector<int64_t> out(ref_times_ns.size(), -1);
    if (ref_times_ns.empty() || aux_times_ns.empty()) {
        return out;
    }
    size_t j = 0;
    for (size_t i = 0; i < ref_times_ns.size(); ++i) {
        const int64_t target = ref_times_ns[i];
        if (aux_times_ns[0] > target) {
            continue;  // No causal (past or simultaneous) observation exists yet.
        }
        while (j + 1 < aux_times_ns.size() && aux_times_ns[j + 1] <= target) {
            ++j;
        }
        const int64_t age = target - aux_times_ns[j];
        if (age >= 0 && (max_staleness_ns <= 0 || age <= max_staleness_ns)) {
            out[i] = static_cast<int64_t>(j);
        }
    }
    return out;
}

}  // namespace cloud
}  // namespace autoloop
