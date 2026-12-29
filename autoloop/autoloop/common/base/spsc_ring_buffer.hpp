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
 * @file spsc_ring_buffer.hpp
 * @brief Wait-free cache-line-aligned SPSC ring buffer for real-time L0->L1 hot paths.
 *
 * Design invariants (First Principles):
 * - Zero heap allocation after construction (bounded deterministic RAM).
 * - Acquire/Release atomics on separate 64-byte cache lines eliminate false sharing.
 * - Never blocks the producer (sensor/control thread); returns false and increments
 *   dropped_count() under backpressure so L0 control jitter stays bounded.
 */

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <utility>

namespace autoloop {
namespace common {

template <typename T, size_t Capacity>
class SpscRingBuffer {
    static_assert(Capacity >= 2 && (Capacity & (Capacity - 1)) == 0,
                  "SpscRingBuffer Capacity must be a power of two >= 2");

public:
    SpscRingBuffer() = default;
    SpscRingBuffer(const SpscRingBuffer&) = delete;
    SpscRingBuffer& operator=(const SpscRingBuffer&) = delete;

    /// Producer thread only: move item into ring. Returns false if full.
    bool TryPush(T&& item) noexcept {
        const size_t head = head_.load(std::memory_order_relaxed);
        const size_t next = (head + 1U) & kMask;
        if (next == tail_.load(std::memory_order_acquire)) {
            dropped_.fetch_add(1U, std::memory_order_relaxed);
            return false;
        }
        storage_[head] = std::move(item);
        head_.store(next, std::memory_order_release);
        return true;
    }

    /// Producer thread only: copy item into ring. Returns false if full.
    bool TryPush(const T& item) {
        T copy(item);
        return TryPush(std::move(copy));
    }

    /// Consumer thread only: pop oldest item. Returns false if empty.
    bool TryPop(T* out) noexcept {
        if (out == nullptr) {
            return false;
        }
        const size_t tail = tail_.load(std::memory_order_relaxed);
        if (tail == head_.load(std::memory_order_acquire)) {
            return false;
        }
        *out = std::move(storage_[tail]);
        tail_.store((tail + 1U) & kMask, std::memory_order_release);
        return true;
    }

    /// Approximate number of elements currently queued.
    size_t SizeApprox() const noexcept {
        const size_t head = head_.load(std::memory_order_acquire);
        const size_t tail = tail_.load(std::memory_order_acquire);
        return (head - tail) & kMask;
    }

    bool EmptyApprox() const noexcept { return SizeApprox() == 0; }
    static constexpr size_t MaxUsableCapacity() noexcept { return Capacity - 1U; }
    uint64_t dropped_count() const noexcept {
        return dropped_.load(std::memory_order_relaxed);
    }

private:
    static constexpr size_t kMask = Capacity - 1U;

    alignas(64) std::atomic<size_t> head_{0};
    alignas(64) std::atomic<size_t> tail_{0};
    alignas(64) std::atomic<uint64_t> dropped_{0};
    std::array<T, Capacity> storage_{};
};

}  // namespace common
}  // namespace autoloop
