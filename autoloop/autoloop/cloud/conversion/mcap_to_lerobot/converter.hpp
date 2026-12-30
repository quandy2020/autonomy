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
 * @file converter.hpp
 * @brief End-to-end MCAP episode to LeRobot v2.1 multi-modal converter (tensors + MP4 + PrivacyGate).
 */

#include <cstdint>
#include <string>

#include "cloud/conversion/mcap_to_lerobot/field_mapping.hpp"
#include "cloud/ingestion/record_receiver/privacy_gate.hpp"
#include "common/base/status.hpp"

namespace autoloop {
namespace cloud {

struct ConvertOptions {
    double fps{10.0};
    int64_t max_skew_ns{100'000'000};
    std::string reference_channel{"/cmd_vel"};
    bool causal_only{true};  ///< Enforce aux_t <= ref_t to prevent look-ahead leakage.
    bool encode_mp4{true};   ///< Encode decoded sensor_msgs::Image frames to MP4 via FFmpeg.
    bool require_privacy_attestation{false};  ///< Block unattested camera episodes via PrivacyGate.
    bool require_plate_blur{false};
    bool has_privacy_meta{false};
    PrivacyMetadata privacy_meta{};
};

class Converter {
public:
    common::Status Init();

    /**
     * @brief Validate (SnapshotWriter or recorder layout), enforce PrivacyGate, parse,
     *        causally align, decode numeric/video streams, and write LeRobot v2.1 atomically.
     */
    common::Status ConvertEpisode(const std::string& episode_dir,
                                  const std::string& out_dir,
                                  const ConvertOptions& options = {});

    FieldMapping& mapping() { return mapping_; }
    bool ok() const { return ok_; }

private:
    bool ok_{false};
    FieldMapping mapping_;
};

}  // namespace cloud
}  // namespace autoloop
