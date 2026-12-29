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
 * @file disk_guard.hpp
 * @brief First-principles disk space circuit breaker & P3/P2 FIFO eviction.
 *
 * Never allows recorder writes to exhaust robot storage (ENOSPC), which would
 * otherwise break SafetyLatch writes and the main navigation stack.
 */

#include <cstdint>
#include <string>

namespace autoloop {
namespace robot {
namespace recorder {

struct DiskGuardResult {
    bool write_allowed{false};
    uint64_t available_bytes{0};
    uint32_t evicted_episodes{0};
};

/**
 * @brief Ensure at least min_free_bytes are available under dir.
 *
 * If free space is below min_free_bytes, evicts oldest non-P0 episode groups
 * (manifest + mcap + sidecar + overlay + observations) from dir. P0 episodes
 * are protected from automatic eviction.
 */
DiskGuardResult EnsureDiskHeadroom(const std::string& dir,
                                   uint64_t min_free_bytes = 256ULL * 1024 *
                                                             1024);

}  // namespace recorder
}  // namespace robot
}  // namespace autoloop
