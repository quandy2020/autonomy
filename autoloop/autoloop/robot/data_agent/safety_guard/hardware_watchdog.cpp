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
 * @file hardware_watchdog.cpp
 * @brief Fail-closed heartbeat watchdog with Linux /dev/watchdog support.
 */

#include "robot/data_agent/safety_guard/hardware_watchdog.hpp"

#ifdef __linux__
#include <fcntl.h>
#include <linux/watchdog.h>
#include <sys/ioctl.h>
#include <unistd.h>
#endif

namespace autoloop {
namespace robot {

HardwareWatchdog::HardwareWatchdog(int64_t timeout_ns)
    : timeout_ns_(timeout_ns > 0 ? timeout_ns : 500'000'000) {}

HardwareWatchdog::~HardwareWatchdog() {
#ifdef __linux__
    if (fd_ >= 0) {
        // Magic close ('V') disarms hardware watchdog cleanly on normal shutdown.
        const char magic = 'V';
        (void)::write(fd_, &magic, 1);
        ::close(fd_);
        fd_ = -1;
    }
#endif
}

common::Status HardwareWatchdog::AttachDevice(const std::string& device_path) {
#ifdef __linux__
    if (device_path.empty()) {
        return common::Status::Error("empty watchdog device path");
    }
    int fd = ::open(device_path.c_str(), O_RDWR | O_CLOEXEC);
    if (fd < 0) {
        return common::Status::Error("open watchdog device failed");
    }
    int sec = static_cast<int>(timeout_ns_ / 1'000'000'000LL);
    if (sec < 1) sec = 1;
    (void)::ioctl(fd, WDIOC_SETTIMEOUT, &sec);
    if (fd_ >= 0) {
        ::close(fd_);
    }
    fd_ = fd;
    return common::Status::OK();
#else
    (void)device_path;
    return common::Status::Error("hardware watchdog requires Linux");
#endif
}

common::Status HardwareWatchdog::Feed(int64_t now_mono_ns) {
    if (now_mono_ns <= 0) {
        return common::Status::Error("invalid monotonic timestamp");
    }
    if (tripped_.load(std::memory_order_acquire)) {
        return common::Status::Error("watchdog already tripped");
    }
    const int64_t prev = last_feed_ns_.load(std::memory_order_acquire);
    if (prev > 0 && now_mono_ns > prev && (now_mono_ns - prev) > timeout_ns_) {
        tripped_.store(true, std::memory_order_release);
        return common::Status::Error("watchdog deadline expired before feed");
    }
#ifdef __linux__
    if (fd_ >= 0) {
        if (::ioctl(fd_, WDIOC_KEEPALIVE, 0) != 0) {
            tripped_.store(true, std::memory_order_release);
            return common::Status::Error("WDIOC_KEEPALIVE failed");
        }
    }
#endif
    last_feed_ns_.store(now_mono_ns, std::memory_order_release);
    feeds_.fetch_add(1U, std::memory_order_relaxed);
    return common::Status::OK();
}

bool HardwareWatchdog::IsTripped(int64_t now_mono_ns) {
    if (tripped_.load(std::memory_order_acquire)) {
        return true;
    }
    const int64_t last = last_feed_ns_.load(std::memory_order_acquire);
    if (last == 0) {
        return false;  // Not yet armed.
    }
    if (now_mono_ns < last || (now_mono_ns - last) > timeout_ns_) {
        tripped_.store(true, std::memory_order_release);
        return true;
    }
    return false;
}

void HardwareWatchdog::Trip() {
    tripped_.store(true, std::memory_order_release);
}

void HardwareWatchdog::Reset(int64_t now_mono_ns) {
    last_feed_ns_.store(now_mono_ns, std::memory_order_release);
    tripped_.store(false, std::memory_order_release);
}

}  // namespace robot
}  // namespace autoloop
