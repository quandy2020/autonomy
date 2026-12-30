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
 * @file upload.hpp
 * @brief Policy-gated atomic episode upload (Wi-Fi/charging/byte budget/two-phase metadata).
 */

#include <cstdint>
#include <string>

namespace autoloop {
namespace robot {
namespace recorder {

/**
 * @brief Edge upload policy modeled after AD fleet bandwidth governance.
 */
struct UploadPolicy {
    bool wifi_connected{true};         ///< Current robot Wi-Fi link state.
    bool charging{true};               ///< Current charging-dock state.
    bool require_wifi{false};          ///< Defer non-P0 uploads when off Wi-Fi.
    bool require_charging{false};      ///< Defer heavy MCAP uploads until docked.
    bool p0_bypass_gate{true};         ///< P0 safety/failure bypasses Wi-Fi/charging gates.
    bool metadata_only{false};         ///< Two-phase upload: ship sidecar/manifest first, defer MCAP.
    uint64_t max_bytes_budget{0};      ///< Per-run byte cap (0 = unlimited; P0 bypasses).
    uint64_t max_bytes_per_sec{0};     ///< Bandwidth throttle in B/s (0 = unlimited).
    uint64_t resumable_chunk_bytes{0}; ///< >0 enables HEAD+PATCH resumable chunked HTTP upload.
    std::string ca_cert_pem;           ///< Optional CA PEM bundle for HTTPS/mTLS server verification.
    std::string client_cert_pem;       ///< Optional client X.509 cert PEM for mTLS.
    std::string client_key_pem;        ///< Optional client private key PEM for mTLS.
    bool verify_tls_peer{true};        ///< Verify server cert when using HTTPS.
};

/**
 * @brief Counts from one UploadEpisodes run.
 */
struct UploadReport {
    int copied{0};           ///< Successfully copied files.
    int resumed{0};          ///< Files uploaded via resumable PATCH or skipped as already complete.
    int skipped{0};          ///< Manifest said do not upload.
    int deferred{0};         ///< Deferred by network/charging/byte-budget gate.
    int failed{0};           ///< I/O failures.
    uint64_t bytes_copied{0};///< Total bytes transferred this run.
    std::string reason;      ///< First failure reason, if any.
};

/**
 * @brief Copy admitted episode files from src_dir to dest_dir using default policy.
 */
bool UploadEpisodes(const std::string& src_dir, const std::string& dest_dir,
                    UploadReport* report = nullptr);

/**
 * @brief Copy admitted episode files enforcing UploadPolicy (priority-ordered: P0 first).
 */
bool UploadEpisodesWithPolicy(const std::string& src_dir,
                              const std::string& dest_dir,
                              const UploadPolicy& policy,
                              UploadReport* report = nullptr);

}  // namespace recorder
}  // namespace robot
}  // namespace autoloop
