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
 * @file video_encoder.hpp
 * @brief LeRobot v2.1 camera frame index & real FFmpeg MP4 video encoder (H.264 / MPEG-4).
 */

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "common/base/status.hpp"

namespace autoloop {
namespace cloud {

class VideoEncoder {
public:
    common::Status Init();

    /**
     * @brief Write deterministic frame-index metadata for a camera feature stream.
     */
    common::Status WriteFrameIndex(const std::string& out_dir,
                                   const std::string& feature_name,
                                   const std::vector<int64_t>& timestamps_ns,
                                   const std::vector<size_t>& frame_sizes,
                                   double fps = 10.0);

    /**
     * @brief Encode raw RGB24 frames into an atomic MP4 file via FFmpeg (H.264 or MPEG-4).
     * @param [in] out_mp4_path: Target .mp4 file path.
     * @param [in] width: Frame width (must be positive and even).
     * @param [in] height: Frame height (must be positive and even).
     * @param [in] fps: Frames per second (> 0).
     * @param [in] rgb24_frames: Sequence of width*height*3 byte buffers.
     * @param [out] codec_used: Optional name of encoder selected (e.g. libx264 / mpeg4).
     */
    common::Status EncodeRgbToMp4(
        const std::string& out_mp4_path, int width, int height, int fps,
        const std::vector<std::vector<uint8_t>>& rgb24_frames,
        std::string* codec_used = nullptr);

    static bool FfmpegAvailable();
    bool ok() const { return ok_; }

private:
    bool ok_{false};
};

}  // namespace cloud
}  // namespace autoloop
