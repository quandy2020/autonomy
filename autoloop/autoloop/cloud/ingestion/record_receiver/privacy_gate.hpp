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
 * @file privacy_gate.hpp
 * @brief Data compliance & cryptographic desensitization attestation gate.
 */

#include <string>

#include "common/base/status.hpp"

namespace autoloop {
namespace cloud {

struct PrivacyMetadata {
    bool contains_camera_frames{false};
    bool desensitized{false};
    bool face_blur_applied{false};
    bool plate_blur_applied{false};
    std::string privacy_policy_version;
    std::string expected_frame_sha256;  ///< Optional frame digest to bind against attestation.
    std::string attestation_sha256;     ///< Digest emitted by CameraDriver::DesensitizeRois.
};

struct PrivacyGateResult {
    bool compliant{false};
    std::string reason;
};

/**
 * @brief Enforce privacy compliance & optional SHA-256 blur attestation before training admission.
 */
class PrivacyGate {
public:
    PrivacyGateResult Evaluate(const PrivacyMetadata& meta,
                               bool require_plate_blur = false) const;
};

}  // namespace cloud
}  // namespace autoloop
