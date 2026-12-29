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
 * @file ed25519_util.hpp
 * @brief Asymmetric Ed25519 PKI keygen, signing, and fail-closed verification (OpenSSL EVP).
 *
 * First-principles security property:
 * Cloud publishing holds the 32-byte private key; edge robots only hold the
 * 32-byte public key. Compromising a robot cannot forge signed OTA artifacts
 * for the rest of the fleet.
 */

#include <string>
#include <string_view>

namespace autoloop {
namespace common {

struct Ed25519KeyPair {
    std::string public_key_hex;   ///< 64 lowercase hex chars (32 raw bytes).
    std::string private_key_hex;  ///< 64 lowercase hex chars (32 raw bytes).
};

/// Returns true when built with OpenSSL Ed25519 support.
bool Ed25519Available();

/// Generate a fresh Ed25519 key pair using OpenSSL CSPRNG.
bool GenerateEd25519KeyPair(Ed25519KeyPair* out);

/// Sign arbitrary message bytes with 32-byte hex private key -> 128-char hex signature.
bool Ed25519SignHex(std::string_view private_key_hex, std::string_view message,
                    std::string* signature_hex);

/// Verify 128-char hex Ed25519 signature against 64-char hex public key (fail-closed).
bool Ed25519VerifyHex(std::string_view public_key_hex, std::string_view message,
                      std::string_view signature_hex);

}  // namespace common
}  // namespace autoloop
