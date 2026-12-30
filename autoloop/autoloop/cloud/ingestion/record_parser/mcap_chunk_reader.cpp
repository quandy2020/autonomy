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
 * @file mcap_chunk_reader.cpp
 * @brief Streaming MCAP reader supporting standard Foxglove MCAP (0x01..0x06 Zstd + CRC32)
 *        and SnapshotWriter local 0x05 dialect without buffering the entire file in RAM.
 */

#include "cloud/ingestion/record_parser/mcap_chunk_reader.hpp"

#include <array>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <string>
#include <unordered_map>

#ifdef AUTOLOOP_WITH_ZSTD
#include <zstd.h>
#endif

namespace autoloop {
namespace cloud {
namespace {

constexpr char kMagic[] = "\x89MCAP0\r\n";
constexpr uint64_t kMaxRecordBytes = 256ULL * 1024ULL * 1024ULL;

enum McapOpcode : uint8_t {
    kHeader = 0x01,
    kFooter = 0x02,
    kSchema = 0x03,
    kChannel = 0x04,
    kMessage = 0x05,
    kChunk = 0x06,
    kDataEnd = 0x0F,
};

uint16_t ReadU16(const char* p) {
    return static_cast<uint16_t>(static_cast<unsigned char>(p[0])) |
           (static_cast<uint16_t>(static_cast<unsigned char>(p[1])) << 8U);
}

uint32_t ReadU32(const char* p) {
    uint32_t v = 0;
    for (int k = 0; k < 4; ++k) {
        v |= static_cast<uint32_t>(static_cast<unsigned char>(p[k]))
             << (8U * k);
    }
    return v;
}

uint64_t ReadU64(const char* p) {
    uint64_t v = 0;
    for (int k = 0; k < 8; ++k) {
        v |= static_cast<uint64_t>(static_cast<unsigned char>(p[k]))
             << (8U * k);
    }
    return v;
}

bool ReadStr(const char* data, size_t size, size_t* off, std::string* out) {
    if (*off + 4U > size) {
        return false;
    }
    const uint32_t n = ReadU32(data + *off);
    *off += 4U;
    if (n > size - *off) {
        return false;
    }
    out->assign(data + *off, n);
    *off += n;
    return true;
}

uint32_t Crc32(const char* data, size_t len) {
    static const std::array<uint32_t, 256> kTable = []() {
        std::array<uint32_t, 256> t{};
        for (uint32_t i = 0; i < 256; ++i) {
            uint32_t c = i;
            for (int k = 0; k < 8; ++k) {
                c = (c & 1u) ? (0xEDB88320u ^ (c >> 1U)) : (c >> 1U);
            }
            t[i] = c;
        }
        return t;
    }();
    uint32_t c = ~0u;
    const auto* p = reinterpret_cast<const uint8_t*>(data);
    for (size_t i = 0; i < len; ++i) {
        c = kTable[(c ^ p[i]) & 0xffu] ^ (c >> 8U);
    }
    return ~c;
}

struct ChannelInfo {
    std::string topic;
    std::string schema_name;
};

bool ParseDialectMessage(const char* rec, size_t size, robot::Sample* out) {
    size_t j = 0;
    if (!ReadStr(rec, size, &j, &out->channel)) return false;
    if (!ReadStr(rec, size, &j, &out->message_type)) return false;
    if (j + 24U > size) return false;
    out->clock.set_mono_ns(static_cast<int64_t>(ReadU64(rec + j)));
    j += 8U;
    out->clock.set_utc_ns(static_cast<int64_t>(ReadU64(rec + j)));
    j += 8U;
    out->sequence = ReadU32(rec + j);
    j += 4U;
    out->flags = static_cast<uint16_t>(ReadU32(rec + j));
    j += 4U;
    if (!ReadStr(rec, size, &j, &out->payload)) return false;
    return j == size;
}

}  // namespace

bool ReadMcapSamples(const std::string& path,
                     std::vector<robot::Sample>* out) {
    if (out == nullptr || path.empty()) {
        return false;
    }
    std::ifstream in(path, std::ios::binary | std::ios::ate);
    if (!in) {
        return false;
    }
    const std::streamoff total_size = in.tellg();
    if (total_size < 8) {
        return false;
    }
    in.seekg(0, std::ios::beg);
    std::array<char, 8> magic{};
    in.read(magic.data(), 8);
    if (in.gcount() != 8 || std::memcmp(magic.data(), kMagic, 8) != 0) {
        return false;
    }

    bool standard_mcap = false;
    std::unordered_map<uint16_t, std::string> schemas;
    std::unordered_map<uint16_t, ChannelInfo> channels;

    auto handle_standard_record = [&](uint8_t op, const char* data,
                                      size_t len) -> bool {
        if (op == kSchema) {
            if (len < 2U) return false;
            const uint16_t id = ReadU16(data);
            size_t off = 2U;
            std::string name;
            std::string enc;
            std::string sdata;
            if (!ReadStr(data, len, &off, &name) ||
                !ReadStr(data, len, &off, &enc) ||
                !ReadStr(data, len, &off, &sdata)) {
                return false;
            }
            schemas[id] = std::move(name);
            return true;
        }
        if (op == kChannel) {
            if (len < 4U) return false;
            const uint16_t cid = ReadU16(data);
            const uint16_t sid = ReadU16(data + 2U);
            size_t off = 4U;
            std::string topic;
            std::string enc;
            if (!ReadStr(data, len, &off, &topic) ||
                !ReadStr(data, len, &off, &enc)) {
                return false;
            }
            channels[cid] = {std::move(topic), schemas[sid]};
            return true;
        }
        if (op == kMessage) {
            if (len < 22U) return false;
            const uint16_t cid = ReadU16(data);
            robot::Sample s;
            s.sequence = ReadU32(data + 2U);
            const int64_t log_t = static_cast<int64_t>(ReadU64(data + 6U));
            const int64_t pub_t = static_cast<int64_t>(ReadU64(data + 14U));
            s.clock.set_mono_ns(log_t);
            s.clock.set_utc_ns(pub_t > 0 ? pub_t : log_t);
            s.payload.assign(data + 22U, len - 22U);
            auto it = channels.find(cid);
            if (it != channels.end()) {
                s.channel = it->second.topic;
                s.message_type = it->second.schema_name;
            }
            out->push_back(std::move(s));
            return true;
        }
        return true;
    };

    std::string rec_buf;
    while (in) {
        uint8_t op = 0;
        in.read(reinterpret_cast<char*>(&op), 1);
        if (in.gcount() != 1) {
            break;
        }
        std::array<char, 8> lenb{};
        in.read(lenb.data(), 8);
        if (in.gcount() != 8) {
            return false;
        }
        const uint64_t len = ReadU64(lenb.data());
        const std::streamoff pos = in.tellg();
        if (pos < 0 || len > static_cast<uint64_t>(total_size - pos) ||
            len > kMaxRecordBytes) {
            return false;
        }

        if (op == kDataEnd || op == kFooter) {
            break;
        }
        if (op == kHeader) {
            standard_mcap = true;
            in.seekg(static_cast<std::streamoff>(len), std::ios::cur);
            continue;
        }
        if (op != kSchema && op != kChannel && op != kMessage &&
            op != kChunk) {
            // Skip metadata/statistics/index records without allocating RAM.
            in.seekg(static_cast<std::streamoff>(len), std::ios::cur);
            continue;
        }

        rec_buf.resize(static_cast<size_t>(len));
        if (len > 0) {
            in.read(rec_buf.data(), static_cast<std::streamsize>(len));
            if (static_cast<uint64_t>(in.gcount()) != len) {
                return false;
            }
        }

        if (op == kSchema || op == kChannel) {
            standard_mcap = true;
            if (!handle_standard_record(op, rec_buf.data(), rec_buf.size())) {
                return false;
            }
            continue;
        }

        if (op == kChunk) {
            standard_mcap = true;
            if (rec_buf.size() < 40U) {
                return false;
            }
            const uint64_t uncomp_size = ReadU64(rec_buf.data() + 16U);
            const uint32_t uncomp_crc = ReadU32(rec_buf.data() + 24U);
            size_t off = 28U;
            std::string compression;
            if (!ReadStr(rec_buf.data(), rec_buf.size(), &off, &compression) ||
                off + 8U > rec_buf.size()) {
                return false;
            }
            const uint64_t comp_len = ReadU64(rec_buf.data() + off);
            off += 8U;
            if (comp_len > rec_buf.size() - off ||
                uncomp_size > kMaxRecordBytes) {
                return false;
            }

            std::string raw;
            if (compression.empty()) {
                raw.assign(rec_buf.data() + off, static_cast<size_t>(comp_len));
            } else if (compression == "zstd") {
#ifdef AUTOLOOP_WITH_ZSTD
                raw.resize(static_cast<size_t>(uncomp_size));
                const size_t dsize = ZSTD_decompress(
                    raw.data(), raw.size(), rec_buf.data() + off,
                    static_cast<size_t>(comp_len));
                if (ZSTD_isError(dsize)) {
                    return false;
                }
                raw.resize(dsize);
#else
                return false;
#endif
            } else {
                return false;
            }

            if (uncomp_crc != 0 &&
                Crc32(raw.data(), raw.size()) != uncomp_crc) {
                return false;
            }

            size_t roff = 0;
            while (roff + 9U <= raw.size()) {
                const uint8_t iop = static_cast<uint8_t>(raw[roff]);
                const uint64_t ilen = ReadU64(raw.data() + roff + 1U);
                roff += 9U;
                if (ilen > raw.size() - roff) {
                    return false;
                }
                if (!handle_standard_record(iop, raw.data() + roff,
                                            static_cast<size_t>(ilen))) {
                    return false;
                }
                roff += static_cast<size_t>(ilen);
            }
            continue;
        }

        if (op == kMessage) {
            if (standard_mcap) {
                if (!handle_standard_record(op, rec_buf.data(),
                                            rec_buf.size())) {
                    return false;
                }
            } else {
                robot::Sample s;
                if (!ParseDialectMessage(rec_buf.data(), rec_buf.size(), &s)) {
                    return false;
                }
                out->push_back(std::move(s));
            }
        }
    }
    return true;
}

}  // namespace cloud
}  // namespace autoloop
