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
 * @file clock_alignment.hpp
 * @brief DualClock monotonic verification and nearest-neighbor stream alignment.
 */

#include <cstdint>
#include <vector>

#include "common/base/status.hpp"

namespace autoloop {
namespace cloud {

class ClockAlignment {
public:
    common::Status Init();

    /**
     * @brief Verify timestamps are monotonically non-decreasing.
     */
    static bool IsMonotonic(const std::vector<int64_t>& timestamps_ns);

    /**
     * @brief Align sorted aux_times to sorted ref_times within max_skew_ns (symmetric).
     * @return Index into aux_times for each ref_time, or -1 if no sample within skew.
     */
    static std::vector<int64_t> AlignNearest(
        const std::vector<int64_t>& ref_times_ns,
        const std::vector<int64_t>& aux_times_ns,
        int64_t max_skew_ns = 100'000'000);

    /**
     * @brief Strictly causal alignment (Zero-Order Hold): only selects aux_t <= ref_t
     * within max_staleness_ns. Prevents look-ahead leakage when training P(a_t | o_<=t).
     */
    static std::vector<int64_t> AlignCausal(
        const std::vector<int64_t>& ref_times_ns,
        const std::vector<int64_t>& aux_times_ns,
        int64_t max_staleness_ns = 100'000'000);

    bool ok() const { return ok_; }

private:
    bool ok_{false};
};

}  // namespace cloud
}  // namespace autoloop
