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
 * @file record_receiver.hpp
 * @brief Episode validation, privacy compliance enforcement, and atomic cloud archival.
 *
 * Supports both edge episode layouts:
 *   1. DataAgent/SnapshotWriter: <dir>/snapshot.mcap + <dir>/sidecar.pb
 *   2. autoloop.recorder:        <dir>/<id>.mcap (or direct .mcap path) +
 *                                <id>.manifest.json + <id>.sidecar.pb
 */

#include <string>

#include "cloud/ingestion/record_receiver/archive_store.hpp"
#include "cloud/ingestion/record_receiver/privacy_gate.hpp"
#include "common/base/status.hpp"

namespace autoloop {
namespace cloud {

class RecordReceiver {
public:
    explicit RecordReceiver(std::string archive_root);

    /**
     * @brief Validate hash + version quadruple for either SnapshotWriter or recorder layout.
     * @param [in] episode_path: Episode directory or direct .mcap file path.
     * @param [out] sidecar_out: Canonical common::EpisodeSidecar populated on success.
     * @param [out] mcap_path_out: Optional resolved .mcap file path.
     */
    static common::Status Validate(const std::string& episode_path,
                                   common::EpisodeSidecar* sidecar_out = nullptr,
                                   std::string* mcap_path_out = nullptr);

    /**
     * @brief Load optional <dir>/privacy.json or <stem>.privacy.json into PrivacyMetadata.
     */
    static bool LoadPrivacyMetadata(const std::string& episode_path,
                                    PrivacyMetadata* meta);

    /**
     * @brief Validate, optionally enforce PrivacyGate, and atomically archive episode.
     */
    common::Status Ingest(const std::string& episode_path,
                          const PrivacyMetadata* privacy_override = nullptr,
                          bool require_plate_blur = false);

private:
    ArchiveStore store_;
};

}  // namespace cloud
}  // namespace autoloop
