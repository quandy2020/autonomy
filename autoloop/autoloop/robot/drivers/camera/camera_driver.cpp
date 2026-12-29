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
 * @file camera_driver.cpp
 * @brief L0 camera driver with frame validation and deterministic ROI privacy desensitization.
 */

#include "robot/drivers/camera/camera_driver.hpp"

#include <algorithm>
#include <array>

#include "common/base/hash_util.hpp"

namespace autoloop {
namespace robot {

common::Status CameraDriver::Init() {
    return Init(0, 0, 3, 200'000'000);
}

common::Status CameraDriver::Init(uint32_t expected_width,
                                  uint32_t expected_height, uint32_t channels,
                                  int64_t watchdog_timeout_ns) {
    if ((channels != 1 && channels != 3 && channels != 4) ||
        watchdog_timeout_ns <= 0) {
        return common::Status::Error("invalid camera config");
    }
    expected_width_ = expected_width;
    expected_height_ = expected_height;
    expected_channels_ = channels;
    watchdog_timeout_ns_ = watchdog_timeout_ns;
    last_frame_ns_ = 0;
    last_seq_ = 0;
    frames_accepted_ = 0;
    frames_dropped_ = 0;
    ok_ = true;
    return common::Status::OK();
}

common::Status CameraDriver::ValidateFrame(const CameraFrame& frame) {
    if (!ok_) {
        return common::Status::Error("camera driver not initialized");
    }
    if (frame.width == 0 || frame.height == 0 ||
        (frame.channels != 1 && frame.channels != 3 && frame.channels != 4)) {
        return common::Status::Error("invalid frame geometry");
    }
    if (expected_width_ > 0 && frame.width != expected_width_) {
        return common::Status::Error("unexpected frame width");
    }
    if (expected_height_ > 0 && frame.height != expected_height_) {
        return common::Status::Error("unexpected frame height");
    }
    const size_t expected_bytes = static_cast<size_t>(frame.width) *
                                  static_cast<size_t>(frame.height) *
                                  static_cast<size_t>(frame.channels);
    if (frame.pixels.size() != expected_bytes) {
        return common::Status::Error("pixel buffer size mismatch");
    }
    if (frame.mono_ns <= 0 ||
        (last_frame_ns_ > 0 && frame.mono_ns < last_frame_ns_)) {
        return common::Status::Error("non-monotonic camera timestamp");
    }
    if (frames_accepted_ > 0 && frame.sequence > last_seq_ + 1) {
        frames_dropped_ += (frame.sequence - last_seq_ - 1);
    }
    last_frame_ns_ = frame.mono_ns;
    last_seq_ = frame.sequence;
    ++frames_accepted_;
    return common::Status::OK();
}

common::Status CameraDriver::DesensitizeRois(
    CameraFrame* frame, const std::vector<ImageRoi>& rois, uint32_t block_size,
    DesensitizedFrameAttestation* attestation) {
    if (frame == nullptr || frame->width == 0 || frame->height == 0 ||
        (frame->channels != 1 && frame->channels != 3 &&
         frame->channels != 4)) {
        return common::Status::Error("invalid camera frame");
    }
    const size_t expected = static_cast<size_t>(frame->width) *
                            static_cast<size_t>(frame->height) *
                            static_cast<size_t>(frame->channels);
    if (frame->pixels.size() != expected) {
        return common::Status::Error("pixel buffer size mismatch");
    }
    const uint32_t blk = std::max<uint32_t>(2U, block_size);
    const std::string raw_sha =
        common::Sha256Hex(frame->pixels.data(), frame->pixels.size());

    size_t blurred = 0;
    const uint32_t ch = frame->channels;
    for (const auto& roi : rois) {
        const uint32_t x0 = std::min(roi.x, frame->width);
        const uint32_t y0 = std::min(roi.y, frame->height);
        const uint32_t x1 = std::min(x0 + roi.width, frame->width);
        const uint32_t y1 = std::min(y0 + roi.height, frame->height);
        if (x1 <= x0 || y1 <= y0) {
            continue;
        }
        for (uint32_t by = y0; by < y1; by += blk) {
            const uint32_t by_end = std::min(by + blk, y1);
            for (uint32_t bx = x0; bx < x1; bx += blk) {
                const uint32_t bx_end = std::min(bx + blk, x1);
                std::array<uint64_t, 4> sum{0, 0, 0, 0};
                uint64_t count = 0;
                for (uint32_t y = by; y < by_end; ++y) {
                    const size_t row_off =
                        static_cast<size_t>(y) * frame->width * ch;
                    for (uint32_t x = bx; x < bx_end; ++x) {
                        const size_t idx = row_off + static_cast<size_t>(x) * ch;
                        for (uint32_t c = 0; c < ch; ++c) {
                            sum[c] += frame->pixels[idx + c];
                        }
                        ++count;
                    }
                }
                if (count == 0) {
                    continue;
                }
                std::array<uint8_t, 4> avg{0, 0, 0, 0};
                for (uint32_t c = 0; c < ch; ++c) {
                    avg[c] = static_cast<uint8_t>(sum[c] / count);
                }
                for (uint32_t y = by; y < by_end; ++y) {
                    const size_t row_off =
                        static_cast<size_t>(y) * frame->width * ch;
                    for (uint32_t x = bx; x < bx_end; ++x) {
                        const size_t idx = row_off + static_cast<size_t>(x) * ch;
                        for (uint32_t c = 0; c < ch; ++c) {
                            frame->pixels[idx + c] = avg[c];
                        }
                    }
                }
            }
        }
        ++blurred;
    }

    if (attestation != nullptr) {
        attestation->applied = true;
        attestation->rois_blurred = blurred;
        attestation->raw_sha256 = raw_sha;
        attestation->blurred_sha256 =
            common::Sha256Hex(frame->pixels.data(), frame->pixels.size());
    }
    return common::Status::OK();
}

bool CameraDriver::IsHealthy(int64_t now_mono_ns) const {
    return ok_ && last_frame_ns_ > 0 && now_mono_ns >= last_frame_ns_ &&
           (now_mono_ns - last_frame_ns_) <= watchdog_timeout_ns_;
}

}  // namespace robot
}  // namespace autoloop
