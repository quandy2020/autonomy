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
 * @file ed25519_util.cpp
 * @brief Asymmetric Ed25519 PKI keygen, signing, and verification backed by OpenSSL EVP.
 */

#include "common/base/ed25519_util.hpp"

#include <array>
#include <cstdint>
#include <vector>

#ifdef AUTOLOOP_WITH_OPENSSL
#include <openssl/evp.h>
#endif

namespace autoloop {
namespace common {
namespace {

std::string ToHex(const uint8_t* data, size_t len) {
    static constexpr char kHex[] = "0123456789abcdef";
    std::string out(len * 2U, '\0');
    for (size_t i = 0; i < len; ++i) {
        out[i * 2U] = kHex[data[i] >> 4U];
        out[i * 2U + 1U] = kHex[data[i] & 0x0FU];
    }
    return out;
}

int HexNibble(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

bool FromHex(std::string_view hex, size_t expected_bytes,
             std::vector<uint8_t>* out) {
    if (out == nullptr || hex.size() != expected_bytes * 2U) {
        return false;
    }
    out->resize(expected_bytes);
    for (size_t i = 0; i < expected_bytes; ++i) {
        const int hi = HexNibble(hex[i * 2U]);
        const int lo = HexNibble(hex[i * 2U + 1U]);
        if (hi < 0 || lo < 0) {
            return false;
        }
        (*out)[i] = static_cast<uint8_t>((hi << 4) | lo);
    }
    return true;
}

}  // namespace

bool Ed25519Available() {
#ifdef AUTOLOOP_WITH_OPENSSL
    return true;
#else
    return false;
#endif
}

bool GenerateEd25519KeyPair(Ed25519KeyPair* out) {
#ifdef AUTOLOOP_WITH_OPENSSL
    if (out == nullptr) {
        return false;
    }
    EVP_PKEY_CTX* pctx = EVP_PKEY_CTX_new_id(EVP_PKEY_ED25519, nullptr);
    if (pctx == nullptr) {
        return false;
    }
    EVP_PKEY* pkey = nullptr;
    bool ok = (EVP_PKEY_keygen_init(pctx) == 1) &&
              (EVP_PKEY_keygen(pctx, &pkey) == 1) && (pkey != nullptr);
    EVP_PKEY_CTX_free(pctx);
    if (!ok) {
        if (pkey) EVP_PKEY_free(pkey);
        return false;
    }
    std::array<uint8_t, 32> pub{};
    std::array<uint8_t, 32> priv{};
    size_t pub_len = pub.size();
    size_t priv_len = priv.size();
    ok = (EVP_PKEY_get_raw_public_key(pkey, pub.data(), &pub_len) == 1) &&
         (EVP_PKEY_get_raw_private_key(pkey, priv.data(), &priv_len) == 1) &&
         (pub_len == 32U) && (priv_len == 32U);
    EVP_PKEY_free(pkey);
    if (!ok) {
        return false;
    }
    out->public_key_hex = ToHex(pub.data(), pub.size());
    out->private_key_hex = ToHex(priv.data(), priv.size());
    return true;
#else
    (void)out;
    return false;
#endif
}

bool Ed25519SignHex(std::string_view private_key_hex, std::string_view message,
                    std::string* signature_hex) {
#ifdef AUTOLOOP_WITH_OPENSSL
    if (signature_hex == nullptr) {
        return false;
    }
    std::vector<uint8_t> priv;
    if (!FromHex(private_key_hex, 32U, &priv)) {
        return false;
    }
    EVP_PKEY* pkey = EVP_PKEY_new_raw_private_key(
        EVP_PKEY_ED25519, nullptr, priv.data(), priv.size());
    if (pkey == nullptr) {
        return false;
    }
    EVP_MD_CTX* mctx = EVP_MD_CTX_new();
    if (mctx == nullptr) {
        EVP_PKEY_free(pkey);
        return false;
    }
    std::array<uint8_t, 64> sig{};
    size_t sig_len = sig.size();
    const bool ok =
        (EVP_DigestSignInit(mctx, nullptr, nullptr, nullptr, pkey) == 1) &&
        (EVP_DigestSign(mctx, sig.data(), &sig_len,
                        reinterpret_cast<const uint8_t*>(message.data()),
                        message.size()) == 1) &&
        (sig_len == 64U);
    EVP_MD_CTX_free(mctx);
    EVP_PKEY_free(pkey);
    if (!ok) {
        return false;
    }
    *signature_hex = ToHex(sig.data(), sig.size());
    return true;
#else
    (void)private_key_hex;
    (void)message;
    (void)signature_hex;
    return false;
#endif
}

bool Ed25519VerifyHex(std::string_view public_key_hex, std::string_view message,
                      std::string_view signature_hex) {
#ifdef AUTOLOOP_WITH_OPENSSL
    std::vector<uint8_t> pub;
    std::vector<uint8_t> sig;
    if (!FromHex(public_key_hex, 32U, &pub) ||
        !FromHex(signature_hex, 64U, &sig)) {
        return false;
    }
    EVP_PKEY* pkey = EVP_PKEY_new_raw_public_key(
        EVP_PKEY_ED25519, nullptr, pub.data(), pub.size());
    if (pkey == nullptr) {
        return false;
    }
    EVP_MD_CTX* mctx = EVP_MD_CTX_new();
    if (mctx == nullptr) {
        EVP_PKEY_free(pkey);
        return false;
    }
    const bool ok =
        (EVP_DigestVerifyInit(mctx, nullptr, nullptr, nullptr, pkey) == 1) &&
        (EVP_DigestVerify(mctx, sig.data(), sig.size(),
                          reinterpret_cast<const uint8_t*>(message.data()),
                          message.size()) == 1);
    EVP_MD_CTX_free(mctx);
    EVP_PKEY_free(pkey);
    return ok;
#else
    (void)public_key_hex;
    (void)message;
    (void)signature_hex;
    return false;
#endif
}

}  // namespace common
}  // namespace autoloop
