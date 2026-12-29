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
 * @file model_sync.hpp
 * @brief Pull published policy with integrity & HMAC authenticity verification, then switch atomically.
 */
#include "common/base/status.hpp"
#include "robot/model_sync/local_registry.hpp"

namespace autoloop {
namespace robot {

class ModelSync {
public:
    ModelSync(std::string registry_root, std::string cache_root);
    common::Status Sync(const std::string& src_artifact, const std::string& version);

    /**
     * @brief Fetch artifact, verify SHA-256 matches expected_sha256, then switch atomically.
     * Deletes the staged file and leaves current untouched on hash mismatch.
     */
    common::Status SyncVerified(const std::string& src_artifact,
                                const std::string& version,
                                const std::string& expected_sha256);

    /**
     * @brief Fail-closed authenticated OTA sync: verifies HMAC-SHA256 signature over
     * (version|dataset_id|expected_sha256) in constant time BEFORE fetching & verifying bytes.
     */
    common::Status SyncAuthenticated(const std::string& src_artifact,
                                     const std::string& version,
                                     const std::string& expected_sha256,
                                     const std::string& dataset_id,
                                     const std::string& signature_hex,
                                     const std::string& signing_key);

    /**
     * @brief Fail-closed asymmetric PKI OTA sync: verifies Ed25519 signature over
     * (version|dataset_id|expected_sha256) using ONLY the robot's 32-byte public key.
     */
    common::Status SyncEd25519(const std::string& src_artifact,
                               const std::string& version,
                               const std::string& expected_sha256,
                               const std::string& dataset_id,
                               const std::string& signature_hex,
                               const std::string& public_key_hex);

    common::Status Rollback() { return registry_.Rollback(); }
    std::string Current() const { return registry_.Current(); }
    std::string Previous() const { return registry_.Previous(); }

private:
    LocalRegistry registry_;
    std::string cache_root_;
};

}  // namespace robot
}  // namespace autoloop
