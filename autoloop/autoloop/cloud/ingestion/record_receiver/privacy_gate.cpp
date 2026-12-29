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
 * @file privacy_gate.cpp
 * @brief Data compliance & cryptographic desensitization attestation gate.
 */

#include "cloud/ingestion/record_receiver/privacy_gate.hpp"

#include "common/base/hash_util.hpp"

namespace autoloop {
namespace cloud {

PrivacyGateResult PrivacyGate::Evaluate(const PrivacyMetadata& meta,
                                        bool require_plate_blur) const {
    PrivacyGateResult r;
    if (!meta.contains_camera_frames) {
        r.compliant = true;
        return r;
    }
    if (meta.privacy_policy_version.empty()) {
        r.reason += "missing_privacy_policy_version;";
    }
    if (!meta.desensitized) {
        r.reason += "not_desensitized;";
    }
    if (!meta.face_blur_applied) {
        r.reason += "face_blur_missing;";
    }
    if (require_plate_blur && !meta.plate_blur_applied) {
        r.reason += "plate_blur_missing;";
    }
    if (!meta.expected_frame_sha256.empty()) {
        if (meta.attestation_sha256.empty() ||
            !common::ConstantTimeEquals(meta.attestation_sha256,
                                        meta.expected_frame_sha256)) {
            r.reason += "blur_attestation_mismatch;";
        }
    }
    r.compliant = r.reason.empty();
    return r;
}

}  // namespace cloud
}  // namespace autoloop
