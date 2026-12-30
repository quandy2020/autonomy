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
 * @file hash_util.cpp
 * @brief Streaming O(1)-RAM SHA-256 and RFC 2104 HMAC-SHA256 implementation.
 */

#include "common/base/hash_util.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <fstream>

namespace autoloop {
namespace common {
namespace {

constexpr uint32_t kK[64] = {
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1,
    0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3,
    0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786,
    0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
    0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147,
    0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13,
    0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
    0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
    0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a,
    0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
    0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};

inline uint32_t Rotr(uint32_t x, uint32_t n) {
    return (x >> n) | (x << (32U - n));
}

std::string BytesToHex(const uint8_t* bytes, size_t len) {
    static constexpr char kHex[] = "0123456789abcdef";
    std::string out(len * 2U, '\0');
    for (size_t i = 0; i < len; ++i) {
        const uint8_t b = bytes[i];
        out[i * 2U] = kHex[b >> 4U];
        out[i * 2U + 1U] = kHex[b & 0x0FU];
    }
    return out;
}

}  // namespace

Sha256Hasher::Sha256Hasher() { Reset(); }

void Sha256Hasher::Reset() {
    state_[0] = 0x6a09e667;
    state_[1] = 0xbb67ae85;
    state_[2] = 0x3c6ef372;
    state_[3] = 0xa54ff53a;
    state_[4] = 0x510e527f;
    state_[5] = 0x9b05688c;
    state_[6] = 0x1f83d9ab;
    state_[7] = 0x5be0cd19;
    buffer_len_ = 0;
    total_bytes_ = 0;
}

void Sha256Hasher::TransformBlock(const uint8_t block[64]) {
    uint32_t w[64];
    for (int i = 0; i < 16; ++i) {
        w[i] = (static_cast<uint32_t>(block[i * 4]) << 24U) |
               (static_cast<uint32_t>(block[i * 4 + 1]) << 16U) |
               (static_cast<uint32_t>(block[i * 4 + 2]) << 8U) |
               static_cast<uint32_t>(block[i * 4 + 3]);
    }
    for (int i = 16; i < 64; ++i) {
        const uint32_t s0 =
            Rotr(w[i - 15], 7) ^ Rotr(w[i - 15], 18) ^ (w[i - 15] >> 3U);
        const uint32_t s1 =
            Rotr(w[i - 2], 17) ^ Rotr(w[i - 2], 19) ^ (w[i - 2] >> 10U);
        w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }
    uint32_t a = state_[0];
    uint32_t b = state_[1];
    uint32_t c = state_[2];
    uint32_t d = state_[3];
    uint32_t e = state_[4];
    uint32_t f = state_[5];
    uint32_t g = state_[6];
    uint32_t hh = state_[7];
    for (int i = 0; i < 64; ++i) {
        const uint32_t S1 = Rotr(e, 6) ^ Rotr(e, 11) ^ Rotr(e, 25);
        const uint32_t ch = (e & f) ^ ((~e) & g);
        const uint32_t temp1 = hh + S1 + ch + kK[i] + w[i];
        const uint32_t S0 = Rotr(a, 2) ^ Rotr(a, 13) ^ Rotr(a, 22);
        const uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
        const uint32_t temp2 = S0 + maj;
        hh = g;
        g = f;
        f = e;
        e = d + temp1;
        d = c;
        c = b;
        b = a;
        a = temp1 + temp2;
    }
    state_[0] += a;
    state_[1] += b;
    state_[2] += c;
    state_[3] += d;
    state_[4] += e;
    state_[5] += f;
    state_[6] += g;
    state_[7] += hh;
}

void Sha256Hasher::Update(const uint8_t* data, size_t len) {
    if (data == nullptr || len == 0) {
        return;
    }
    total_bytes_ += static_cast<uint64_t>(len);
    size_t offset = 0;

    if (buffer_len_ > 0) {
        const size_t fill = std::min(64U - buffer_len_, len);
        std::memcpy(buffer_ + buffer_len_, data, fill);
        buffer_len_ += fill;
        offset += fill;
        if (buffer_len_ == 64U) {
            TransformBlock(buffer_);
            buffer_len_ = 0;
        }
    }
    while (offset + 64U <= len) {
        TransformBlock(data + offset);
        offset += 64U;
    }
    if (offset < len) {
        buffer_len_ = len - offset;
        std::memcpy(buffer_, data + offset, buffer_len_);
    }
}

void Sha256Hasher::Update(std::string_view bytes) {
    Update(reinterpret_cast<const uint8_t*>(bytes.data()), bytes.size());
}

std::array<uint8_t, 32> Sha256Hasher::FinalizeRaw() {
    const uint64_t total_bits = total_bytes_ * 8ULL;
    buffer_[buffer_len_++] = 0x80U;
    if (buffer_len_ > 56U) {
        std::memset(buffer_ + buffer_len_, 0, 64U - buffer_len_);
        TransformBlock(buffer_);
        buffer_len_ = 0;
    }
    std::memset(buffer_ + buffer_len_, 0, 56U - buffer_len_);
    for (int i = 0; i < 8; ++i) {
        buffer_[56 + i] =
            static_cast<uint8_t>((total_bits >> (56 - i * 8)) & 0xFFU);
    }
    TransformBlock(buffer_);

    std::array<uint8_t, 32> digest{};
    for (int i = 0; i < 8; ++i) {
        digest[i * 4] = static_cast<uint8_t>((state_[i] >> 24U) & 0xFFU);
        digest[i * 4 + 1] = static_cast<uint8_t>((state_[i] >> 16U) & 0xFFU);
        digest[i * 4 + 2] = static_cast<uint8_t>((state_[i] >> 8U) & 0xFFU);
        digest[i * 4 + 3] = static_cast<uint8_t>(state_[i] & 0xFFU);
    }
    Reset();
    return digest;
}

std::string Sha256Hasher::FinalizeHex() {
    const auto raw = FinalizeRaw();
    return BytesToHex(raw.data(), raw.size());
}

std::string Sha256Hex(const uint8_t* data, size_t len) {
    Sha256Hasher hasher;
    hasher.Update(data, len);
    return hasher.FinalizeHex();
}

std::string Sha256Hex(std::string_view bytes) {
    return Sha256Hex(reinterpret_cast<const uint8_t*>(bytes.data()),
                     bytes.size());
}

bool Sha256File(const std::string& path, std::string* digest) {
    if (digest == nullptr) {
        return false;
    }
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        return false;
    }
    Sha256Hasher hasher;
    std::array<uint8_t, 65536> buf{};
    while (in) {
        in.read(reinterpret_cast<char*>(buf.data()),
                static_cast<std::streamsize>(buf.size()));
        const std::streamsize got = in.gcount();
        if (got > 0) {
            hasher.Update(buf.data(), static_cast<size_t>(got));
        }
    }
    if (in.bad()) {
        return false;
    }
    *digest = hasher.FinalizeHex();
    return true;
}

std::array<uint8_t, 32> HmacSha256Raw(std::string_view key,
                                      std::string_view message) {
    std::array<uint8_t, 64> key_block{};
    if (key.size() > 64U) {
        Sha256Hasher kh;
        kh.Update(key);
        const auto hashed = kh.FinalizeRaw();
        std::memcpy(key_block.data(), hashed.data(), hashed.size());
    } else if (!key.empty()) {
        std::memcpy(key_block.data(), key.data(), key.size());
    }

    std::array<uint8_t, 64> o_key_pad{};
    std::array<uint8_t, 64> i_key_pad{};
    for (size_t i = 0; i < 64U; ++i) {
        o_key_pad[i] = static_cast<uint8_t>(key_block[i] ^ 0x5CU);
        i_key_pad[i] = static_cast<uint8_t>(key_block[i] ^ 0x36U);
    }

    Sha256Hasher inner;
    inner.Update(i_key_pad.data(), i_key_pad.size());
    inner.Update(message);
    const auto inner_raw = inner.FinalizeRaw();

    Sha256Hasher outer;
    outer.Update(o_key_pad.data(), o_key_pad.size());
    outer.Update(inner_raw.data(), inner_raw.size());
    return outer.FinalizeRaw();
}

std::string HmacSha256Hex(std::string_view key, std::string_view message) {
    const auto raw = HmacSha256Raw(key, message);
    return BytesToHex(raw.data(), raw.size());
}

bool ConstantTimeEquals(std::string_view a, std::string_view b) {
    if (a.size() != b.size()) {
        return false;
    }
    volatile uint8_t diff = 0;
    for (size_t i = 0; i < a.size(); ++i) {
        diff |= static_cast<uint8_t>(a[i] ^ b[i]);
    }
    return diff == 0;
}

}  // namespace common
}  // namespace autoloop
