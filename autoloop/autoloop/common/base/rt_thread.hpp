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
 * @file rt_thread.hpp
 * @brief Real-time CPU core affinity, scheduling policy, and process RSS telemetry.
 *
 * First-principles isolation:
 * Pin L0 control threads to isolated RT cores and relegate L1 DataAgent/Recorder
 * flush workers to housekeeping cores with low priority so background I/O never
 * causes control-loop jitter.
 */

#include <cstdint>

#include "common/base/status.hpp"

namespace autoloop {
namespace common {

enum class ThreadSchedPolicy : int {
    kNormal = 0,
    kBackgroundLow = 1,  ///< Deprioritized housekeeping worker (nice +10 / SCHED_BATCH).
    kRealtimeFifo = 2,   ///< Hard real-time SCHED_FIFO (requires CAP_SYS_NICE).
};

/// Return available hardware concurrency (>= 1).
int GetCpuCount();

/// Pin the calling thread to a specific logical CPU core (Linux pthread_setaffinity_np).
Status PinCurrentThreadToCore(int cpu_core);

/// Configure scheduling policy/priority for the calling thread.
Status SetCurrentThreadPolicy(ThreadSchedPolicy policy, int rt_priority = 50);

/// Read current process resident set size (RSS) in bytes (0 if unsupported).
uint64_t GetProcessRssBytes();

}  // namespace common
}  // namespace autoloop
