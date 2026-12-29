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
 * @file ring_buffer.cpp
 * @brief Mutex-protected ring with monotonic prune.
 */

#include "robot/data_agent/ring_buffer/ring_buffer.hpp"

#include <algorithm>

namespace autoloop {
namespace robot {

RingBuffer::RingBuffer(int64_t window_ns, size_t max_bytes)
    : window_ns_(window_ns), max_bytes_(max_bytes) {}

void RingBuffer::Push(Sample sample) {
    std::lock_guard<std::mutex> lock(mu_);
    const int64_t now = sample.clock.mono_ns();
    current_bytes_ += sample.payload.size();
    q_.push_back(std::move(sample));
    PruneLocked(now);
}

std::vector<Sample> RingBuffer::Snapshot() const {
    std::lock_guard<std::mutex> lock(mu_);
    return {q_.begin(), q_.end()};
}

std::vector<Sample> RingBuffer::TakeAll() {
    std::lock_guard<std::mutex> lock(mu_);
    std::vector<Sample> out;
    out.reserve(q_.size());
    while (!q_.empty()) {
        out.push_back(std::move(q_.front()));
        q_.pop_front();
    }
    current_bytes_ = 0;
    return out;
}

size_t RingBuffer::size() const {
    std::lock_guard<std::mutex> lock(mu_);
    return q_.size();
}

size_t RingBuffer::bytes() const {
    std::lock_guard<std::mutex> lock(mu_);
    return current_bytes_;
}

uint64_t RingBuffer::dropped_count() const {
    std::lock_guard<std::mutex> lock(mu_);
    return dropped_count_;
}

void RingBuffer::PruneLocked(int64_t now_ns) {
    while (!q_.empty() && window_ns_ > 0 &&
           (now_ns - q_.front().clock.mono_ns()) > window_ns_) {
        current_bytes_ -= q_.front().payload.size();
        q_.pop_front();
    }
    if (max_bytes_ > 0) {
        while (q_.size() > 1 && current_bytes_ > max_bytes_) {
            current_bytes_ -= q_.front().payload.size();
            q_.pop_front();
            ++dropped_count_;
        }
    }
}

}  // namespace robot
}  // namespace autoloop
