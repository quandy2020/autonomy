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
 * @file camera_driver.hpp
 * @brief L0 camera driver with frame integrity checks, drop tracking, and ROI privacy blur.
 */

#include <cstdint>
#include <string>
#include <vector>

#include "common/base/status.hpp"

namespace autoloop {
namespace robot {

struct ImageRoi {
    uint32_t x{0};
    uint32_t y{0};
    uint32_t width{0};
    uint32_t height{0};
};

struct CameraFrame {
    int64_t mono_ns{0};
    uint64_t sequence{0};
    uint32_t width{0};
    uint32_t height{0};
    uint32_t channels{3};  ///< 1 (Gray), 3 (RGB/BGR), or 4 (RGBA).
    std::vector<uint8_t> pixels;
};

struct DesensitizedFrameAttestation {
    bool applied{false};
    size_t rois_blurred{0};
    std::string raw_sha256;
    std::string blurred_sha256;
};

class CameraDriver {
public:
    common::Status Init();
    common::Status Init(uint32_t expected_width, uint32_t expected_height,
                        uint32_t channels = 3,
                        int64_t watchdog_timeout_ns = 200'000'000);

    /**
     * @brief Validate frame geometry, byte buffer length, monotonic timestamp, and sequence gaps.
     */
    common::Status ValidateFrame(const CameraFrame& frame);

    /**
     * @brief Apply deterministic in-place pixelation blur over privacy ROIs (faces/plates)
     *        and emit cryptographic SHA-256 attestation binding blurred bytes.
     */
    static common::Status DesensitizeRois(
        CameraFrame* frame, const std::vector<ImageRoi>& rois,
        uint32_t block_size = 8,
        DesensitizedFrameAttestation* attestation = nullptr);

    bool IsHealthy(int64_t now_mono_ns) const;
    bool ok() const { return ok_; }
    uint64_t frames_accepted() const { return frames_accepted_; }
    uint64_t frames_dropped() const { return frames_dropped_; }

private:
    uint32_t expected_width_{0};
    uint32_t expected_height_{0};
    uint32_t expected_channels_{3};
    int64_t watchdog_timeout_ns_{200'000'000};
    int64_t last_frame_ns_{0};
    uint64_t last_seq_{0};
    uint64_t frames_accepted_{0};
    uint64_t frames_dropped_{0};
    bool ok_{false};
};

}  // namespace robot
}  // namespace autoloop
