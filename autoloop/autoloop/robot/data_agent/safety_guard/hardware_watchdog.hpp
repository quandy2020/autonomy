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
 * @file hardware_watchdog.hpp
 * @brief Fail-closed heartbeat watchdog with optional Linux /dev/watchdog ioctl binding.
 */

#include <atomic>
#include <cstdint>
#include <string>

#include "common/base/status.hpp"

namespace autoloop {
namespace robot {

class HardwareWatchdog {
public:
    explicit HardwareWatchdog(int64_t timeout_ns = 500'000'000);
    ~HardwareWatchdog();

    /**
     * @brief Optionally attach to a Linux hardware watchdog character device (e.g. /dev/watchdog).
     * When not attached, runs in deterministic software heartbeat mode for SIL/HIL.
     */
    common::Status AttachDevice(const std::string& device_path);

    /// Pet the watchdog at monotonic timestamp now_mono_ns.
    common::Status Feed(int64_t now_mono_ns);

    /// Check if deadline has expired; transitions to latched tripped state (fail-closed).
    bool IsTripped(int64_t now_mono_ns);

    /// Explicitly arm/trip fail-safe state (e.g. on dual-channel E-stop).
    void Trip();
    void Reset(int64_t now_mono_ns);

    uint64_t feed_count() const {
        return feeds_.load(std::memory_order_relaxed);
    }

private:
    int64_t timeout_ns_{500'000'000};
    int fd_{-1};
    std::atomic<int64_t> last_feed_ns_{0};
    std::atomic<bool> tripped_{false};
    std::atomic<uint64_t> feeds_{0};
};

}  // namespace robot
}  // namespace autoloop
