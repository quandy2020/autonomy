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
 * @file rt_thread.cpp
 * @brief Linux CPU affinity, real-time scheduling, and RSS telemetry helpers.
 */

#include "common/base/rt_thread.hpp"

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <fstream>
#include <thread>

#ifdef __linux__
#include <pthread.h>
#include <sched.h>
#include <sys/resource.h>
#include <unistd.h>
#endif

namespace autoloop {
namespace common {

int GetCpuCount() {
    const unsigned int n = std::thread::hardware_concurrency();
    return n == 0 ? 1 : static_cast<int>(n);
}

Status PinCurrentThreadToCore(int cpu_core) {
    if (cpu_core < 0 || cpu_core >= GetCpuCount()) {
        return Status::Error("cpu_core out of range");
    }
#ifdef __linux__
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(cpu_core, &set);
    const int rc = pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
    if (rc != 0) {
        return Status::Error(std::string("pthread_setaffinity_np: ") +
                             std::strerror(rc));
    }
    return Status::OK();
#else
    return Status::OK();
#endif
}

Status SetCurrentThreadPolicy(ThreadSchedPolicy policy, int rt_priority) {
#ifdef __linux__
    if (policy == ThreadSchedPolicy::kBackgroundLow) {
        if (::setpriority(PRIO_PROCESS, 0, 10) != 0) {
            return Status::Error(std::string("setpriority: ") +
                                 std::strerror(errno));
        }
        return Status::OK();
    }
    if (policy == ThreadSchedPolicy::kRealtimeFifo) {
        sched_param sp{};
        const int min_p = sched_get_priority_min(SCHED_FIFO);
        const int max_p = sched_get_priority_max(SCHED_FIFO);
        sp.sched_priority = std::clamp(rt_priority, min_p, max_p);
        const int rc =
            pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
        if (rc != 0) {
            return Status::Error(std::string("SCHED_FIFO failed: ") +
                                 std::strerror(rc));
        }
        return Status::OK();
    }
    sched_param sp{};
    sp.sched_priority = 0;
    const int rc = pthread_setschedparam(pthread_self(), SCHED_OTHER, &sp);
    if (rc != 0) {
        return Status::Error(std::string("SCHED_OTHER failed: ") +
                             std::strerror(rc));
    }
    return Status::OK();
#else
    (void)policy;
    (void)rt_priority;
    return Status::OK();
#endif
}

uint64_t GetProcessRssBytes() {
#ifdef __linux__
    std::ifstream in("/proc/self/statm");
    uint64_t total_pages = 0;
    uint64_t rss_pages = 0;
    if (!(in >> total_pages >> rss_pages)) {
        return 0;
    }
    const long page_size = ::sysconf(_SC_PAGESIZE);
    if (page_size <= 0) {
        return 0;
    }
    return rss_pages * static_cast<uint64_t>(page_size);
#else
    return 0;
#endif
}

}  // namespace common
}  // namespace autoloop
