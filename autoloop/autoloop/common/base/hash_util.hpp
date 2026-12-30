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
 * @file hash_util.hpp
 * @brief Streaming O(1)-RAM SHA-256, HMAC-SHA256, and constant-time verify.
 */

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>

namespace autoloop {
namespace common {

/**
 * @brief Incremental streaming SHA-256 hasher with O(1) memory footprint.
 *
 * Never buffers the full message in memory; safe for multi-GB MCAP and model
 * weight files on memory-constrained edge robots.
 */
class Sha256Hasher {
public:
    Sha256Hasher();

    /// Reset internal state to hash a new message.
    void Reset();

    /// Feed arbitrary byte chunks into the running digest.
    void Update(const uint8_t* data, size_t len);
    void Update(std::string_view bytes);

    /// Finalize and return the 32-byte raw digest (resets state after call).
    std::array<uint8_t, 32> FinalizeRaw();

    /// Finalize and return the 64-char lowercase hex digest.
    std::string FinalizeHex();

private:
    void TransformBlock(const uint8_t block[64]);

    uint32_t state_[8];
    uint8_t buffer_[64];
    size_t buffer_len_{0};
    uint64_t total_bytes_{0};
};

/**
 * @brief Hex-encoded SHA-256 of a byte buffer (zero-copy streaming).
 * @param [in] data: Bytes.
 * @param [in] len: Length.
 * @return 64-char lowercase hex digest.
 */
std::string Sha256Hex(const uint8_t* data, size_t len);

/**
 * @brief Hex-encoded SHA-256 of a string view.
 * @param [in] bytes: Input.
 * @return 64-char lowercase hex digest.
 */
std::string Sha256Hex(std::string_view bytes);

/**
 * @brief Streaming SHA-256 of a file's contents using a fixed 64 KB buffer.
 * @param [in] path: File path.
 * @param [out] digest: Hex digest on success.
 * @return True if the file was opened and hashed completely without I/O error.
 */
bool Sha256File(const std::string& path, std::string* digest);

/**
 * @brief RFC 2104 HMAC-SHA256 raw 32-byte digest (used for SigV4 key derivation).
 */
std::array<uint8_t, 32> HmacSha256Raw(std::string_view key,
                                      std::string_view message);

/**
 * @brief RFC 2104 HMAC-SHA256 hex digest for cryptographic authenticity.
 * @param [in] key: Shared secret key.
 * @param [in] message: Payload to authenticate.
 * @return 64-char lowercase hex MAC.
 */
std::string HmacSha256Hex(std::string_view key, std::string_view message);

/**
 * @brief Constant-time byte-string comparison resistant to timing side-channels.
 */
bool ConstantTimeEquals(std::string_view a, std::string_view b);

}  // namespace common
}  // namespace autoloop
