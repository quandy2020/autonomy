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
 * @file mcap_writer.cpp
 * @brief Minimal MCAP write/recover; message payload written without a pack buffer.
 */

#include "robot/recorder/mcap_writer.hpp"

#include <algorithm>
#include <array>
#include <cstring>
#include <fstream>
#include <ostream>
#include <unordered_map>

#ifdef AUTOLOOP_WITH_ZSTD
#include <zstd.h>
#endif

namespace autoloop {
namespace robot {
namespace recorder {
namespace {

constexpr char kMagic[] = "\x89MCAP0\r\n";

uint32_t Crc32Update(uint32_t crc, const void* data, size_t len) {
    static const std::array<uint32_t, 256> kTable = []() {
        std::array<uint32_t, 256> t{};
        for (uint32_t i = 0; i < 256; ++i) {
            uint32_t c = i;
            for (int k = 0; k < 8; ++k) {
                c = (c & 1u) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
            }
            t[i] = c;
        }
        return t;
    }();
    uint32_t c = ~crc;
    const auto* p = static_cast<const uint8_t*>(data);
    for (size_t i = 0; i < len; ++i) {
        c = kTable[(c ^ p[i]) & 0xffu] ^ (c >> 8);
    }
    return ~c;
}

enum Opcode : uint8_t {
    kHeader = 0x01,
    kFooter = 0x02,
    kSchema = 0x03,
    kChannel = 0x04,
    kMessage = 0x05,
    kChunk = 0x06,
    kMetadata = 0x0C,
    kStatistics = 0x0B,
    kDataEnd = 0x0F,
};

void PutU8(std::string* o, uint8_t v) { o->push_back(static_cast<char>(v)); }

void PutU16(std::string* o, uint16_t v) {
    o->push_back(static_cast<char>(v & 0xff));
    o->push_back(static_cast<char>((v >> 8) & 0xff));
}

void PutU32(std::string* o, uint32_t v) {
    for (int i = 0; i < 4; ++i) {
        o->push_back(static_cast<char>((v >> (8 * i)) & 0xff));
    }
}

void PutU64(std::string* o, uint64_t v) {
    for (int i = 0; i < 8; ++i) {
        o->push_back(static_cast<char>((v >> (8 * i)) & 0xff));
    }
}

void PutBytes(std::string* o, const std::string& s) {
    PutU32(o, static_cast<uint32_t>(s.size()));
    o->append(s);
}

void WriteBytes(std::ostream& o, const char* p, size_t n) {
    o.write(p, static_cast<std::streamsize>(n));
}

void PutMap(std::string* o,
            const std::unordered_map<std::string, std::string>& kv) {
    PutU32(o, static_cast<uint32_t>(kv.size()));
    for (const auto& [k, v] : kv) {
        PutBytes(o, k);
        PutBytes(o, v);
    }
}

uint16_t ReadU16(const char* p) {
    return static_cast<uint16_t>(static_cast<unsigned char>(p[0])) |
           (static_cast<uint16_t>(static_cast<unsigned char>(p[1])) << 8);
}

uint32_t ReadU32(const char* p) {
    uint32_t v = 0;
    for (int i = 0; i < 4; ++i) {
        v |= static_cast<uint32_t>(static_cast<unsigned char>(p[i])) << (8 * i);
    }
    return v;
}

uint64_t ReadU64(const char* p) {
    uint64_t v = 0;
    for (int i = 0; i < 8; ++i) {
        v |= static_cast<uint64_t>(static_cast<unsigned char>(p[i])) << (8 * i);
    }
    return v;
}

bool ReadString(const char* data, size_t size, size_t* off, std::string* out) {
    if (*off + 4 > size) {
        return false;
    }
    const uint32_t n = ReadU32(data + *off);
    *off += 4;
    if (*off + n > size) {
        return false;
    }
    out->assign(data + *off, n);
    *off += n;
    return true;
}

}  // namespace

McapWriter::~McapWriter() { Close(); }

bool McapWriter::Open(const std::string& path,
                      const proto::EpisodeHeader& header, bool enable_zstd) {
    Close();
    path_ = path;
#ifdef AUTOLOOP_WITH_ZSTD
    compress_zstd_ = enable_zstd;
#else
    (void)enable_zstd;
    compress_zstd_ = false;
#endif
    chunk_buf_.clear();
    chunk_start_ns_ = 0;
    chunk_end_ns_ = 0;
    file_.open(path, std::ios::binary | std::ios::trunc);
    if (!file_) {
        return false;
    }
    file_.write(kMagic, 8);
    data_crc_ = 0;
    WriteHeader();
    std::unordered_map<std::string, std::string> meta;
    meta["episode_id"] = header.episode_id();
    meta["policy_version"] = header.version().policy_version();
    meta["env_version"] = header.version().env_version();
    meta["git_sha"] = header.version().git_sha();
    meta["seed"] = header.version().seed();
    meta["admitted"] = header.admitted() ? "true" : "false";
    meta["time_source"] = proto::TimeSource_Name(header.time_source());
    meta["robot_id"] = header.robot_id();
    return WriteMetadata("autonomy.evidence", meta);
}

void McapWriter::WriteRecord(uint8_t opcode, const std::string& data) {
    char hdr[9];
    hdr[0] = static_cast<char>(opcode);
    const uint64_t len = data.size();
    for (int i = 0; i < 8; ++i) {
        hdr[1 + i] = static_cast<char>((len >> (8 * i)) & 0xff);
    }
    WriteBytes(file_, hdr, 9);
    WriteBytes(file_, data.data(), data.size());
    if (opcode != kDataEnd && opcode != kFooter) {
        data_crc_ = Crc32Update(data_crc_, hdr, 9);
        data_crc_ = Crc32Update(data_crc_, data.data(), data.size());
    }
}

std::string McapWriter::EncodeHeader() const {
    std::string d;
    PutBytes(&d, "autonomy");
    PutBytes(&d, "autoloop.recorder cpp");
    return d;
}

void McapWriter::WriteHeader() { WriteRecord(kHeader, EncodeHeader()); }

std::string McapWriter::EncodeSchema(uint16_t id, const std::string& name,
                                     const std::string& data) const {
    std::string d;
    PutU16(&d, id);
    PutBytes(&d, name);
    PutBytes(&d, "protobuf");
    PutBytes(&d, data);
    return d;
}

std::string McapWriter::EncodeChannel(const ChannelInfo& ch) const {
    std::string d;
    PutU16(&d, ch.channel_id);
    PutU16(&d, ch.schema_id);
    PutBytes(&d, ch.topic);
    PutBytes(&d, "protobuf");
    PutMap(&d, {});
    return d;
}

std::string McapWriter::EncodeMetadata(
    const std::string& name,
    const std::unordered_map<std::string, std::string>& kv) const {
    std::string d;
    PutBytes(&d, name);
    PutMap(&d, kv);
    return d;
}

std::string McapWriter::EncodeStatistics() const {
    std::string d;
    PutU64(&d, message_count_);
    PutU16(&d, static_cast<uint16_t>(channels_written_.size()));
    PutU16(&d, static_cast<uint16_t>(channels_written_.size()));
    PutU32(&d, 0);
    PutU32(&d, metadata_count_);
    PutU32(&d, 0);
    PutU64(&d, message_start_);
    PutU64(&d, message_end_);
    PutU32(&d, static_cast<uint32_t>(channels_.size()));
    for (const auto& [topic, ch] : channels_) {
        PutU16(&d, ch.channel_id);
        PutU64(&d, ch.count);
        (void)topic;
    }
    return d;
}

std::string McapWriter::EncodeFooter(uint64_t summary_start,
                                     uint64_t summary_offset_start,
                                     uint32_t summary_crc) const {
    std::string d;
    PutU64(&d, summary_start);
    PutU64(&d, summary_offset_start);
    PutU32(&d, summary_crc);
    return d;
}

uint16_t McapWriter::EnsureChannel(const Sample& sample) {
    auto it = channels_.find(sample.channel);
    if (it != channels_.end()) {
        return it->second.channel_id;
    }
    ChannelInfo ch;
    ch.schema_id = next_schema_++;
    ch.channel_id = next_channel_++;
    ch.topic = sample.channel;
    ch.schema_name =
        sample.message_type.empty() ? "automsgs.bytes" : sample.message_type;
    ch.schema_data = sample.proto_desc;
    WriteRecord(kSchema,
                EncodeSchema(ch.schema_id, ch.schema_name, ch.schema_data));
    WriteRecord(kChannel, EncodeChannel(ch));
    schemas_written_.emplace_back(ch.schema_name, ch.schema_data);
    channels_written_.push_back(ch);
    channels_.emplace(sample.channel, ch);
    return ch.channel_id;
}

void McapWriter::FlushChunkLocked() {
    if (chunk_buf_.empty() || !file_.is_open()) {
        return;
    }
    const uint32_t uncompressed_crc =
        Crc32Update(0, chunk_buf_.data(), chunk_buf_.size());
    std::string payload;
    std::string compression;
#ifdef AUTOLOOP_WITH_ZSTD
    if (compress_zstd_) {
        const size_t bound = ZSTD_compressBound(chunk_buf_.size());
        payload.resize(bound);
        const size_t csize = ZSTD_compress(payload.data(), bound,
                                           chunk_buf_.data(), chunk_buf_.size(),
                                           3);
        if (!ZSTD_isError(csize) && csize < chunk_buf_.size()) {
            payload.resize(csize);
            compression = "zstd";
        } else {
            payload = chunk_buf_;
            compression.clear();
        }
    } else {
        payload = chunk_buf_;
    }
#else
    payload = chunk_buf_;
#endif
    std::string body;
    body.reserve(40 + compression.size() + payload.size());
    PutU64(&body, chunk_start_ns_);
    PutU64(&body, chunk_end_ns_);
    PutU64(&body, static_cast<uint64_t>(chunk_buf_.size()));
    PutU32(&body, uncompressed_crc);
    PutBytes(&body, compression);
    PutU64(&body, static_cast<uint64_t>(payload.size()));
    body.append(payload);
    WriteRecord(kChunk, body);
    chunk_buf_.clear();
    chunk_start_ns_ = 0;
    chunk_end_ns_ = 0;
}

bool McapWriter::WriteSample(const Sample& sample) {
    if (!file_.is_open()) {
        return false;
    }
    const uint16_t id = EnsureChannel(sample);
    const uint64_t t = static_cast<uint64_t>(sample.clock.monotonic_ns());
    const uint64_t body = 22ull + sample.payload.size();
    std::string prefix;
    prefix.reserve(31);
    PutU8(&prefix, kMessage);
    PutU64(&prefix, body);
    PutU16(&prefix, id);
    PutU32(&prefix, sample.sequence);
    PutU64(&prefix, t);
    PutU64(&prefix, static_cast<uint64_t>(sample.clock.wall_utc_ns()));
    if (compress_zstd_) {
        if (chunk_buf_.empty()) {
            chunk_start_ns_ = t;
            chunk_end_ns_ = t;
        } else {
            chunk_start_ns_ = std::min(chunk_start_ns_, t);
            chunk_end_ns_ = std::max(chunk_end_ns_, t);
        }
        chunk_buf_.append(prefix);
        chunk_buf_.append(sample.payload);
        constexpr size_t kChunkTargetBytes = 256ULL * 1024;
        if (chunk_buf_.size() >= kChunkTargetBytes) {
            FlushChunkLocked();
        }
    } else {
        WriteBytes(file_, prefix.data(), prefix.size());
        WriteBytes(file_, sample.payload.data(), sample.payload.size());
        data_crc_ = Crc32Update(data_crc_, prefix.data(), prefix.size());
        data_crc_ = Crc32Update(data_crc_, sample.payload.data(),
                                sample.payload.size());
    }
    auto it = channels_.find(sample.channel);
    if (it != channels_.end()) {
        ++it->second.count;
    }
    ++message_count_;
    if (message_count_ == 1) {
        message_start_ = t;
        message_end_ = t;
    } else {
        message_start_ = std::min(message_start_, t);
        message_end_ = std::max(message_end_, t);
    }
    return static_cast<bool>(file_);
}

bool McapWriter::Flush() {
    if (!file_.is_open()) {
        return false;
    }
    FlushChunkLocked();
    file_.flush();
    return static_cast<bool>(file_);
}

bool McapWriter::WriteMetadata(
    const std::string& name,
    const std::unordered_map<std::string, std::string>& kv) {
    if (!file_.is_open()) {
        return false;
    }
    const std::string rec = EncodeMetadata(name, kv);
    WriteRecord(kMetadata, rec);
    metadata_records_.push_back(rec);
    ++metadata_count_;
    return static_cast<bool>(file_);
}

bool McapWriter::Close() {
    if (!file_.is_open()) {
        return true;
    }
    FlushChunkLocked();
    std::string data_end;
    PutU32(&data_end, data_crc_);
    WriteRecord(kDataEnd, data_end);

    const uint64_t summary_start =
        static_cast<uint64_t>(file_.tellp());
    uint32_t summary_crc = 0;
    auto WriteSummary = [&](uint8_t op, const std::string& body) {
        char hdr[9];
        hdr[0] = static_cast<char>(op);
        const uint64_t len = body.size();
        for (int i = 0; i < 8; ++i) {
            hdr[1 + i] = static_cast<char>((len >> (8 * i)) & 0xff);
        }
        WriteBytes(file_, hdr, 9);
        WriteBytes(file_, body.data(), body.size());
        summary_crc = Crc32Update(summary_crc, hdr, 9);
        summary_crc = Crc32Update(summary_crc, body.data(), body.size());
    };
    for (size_t i = 0; i < channels_written_.size(); ++i) {
        const auto& ch = channels_written_[i];
        WriteSummary(kSchema,
                     EncodeSchema(ch.schema_id, ch.schema_name, ch.schema_data));
        WriteSummary(kChannel, EncodeChannel(ch));
    }
    for (const auto& rec : metadata_records_) {
        WriteSummary(kMetadata, rec);
    }
    WriteSummary(kStatistics, EncodeStatistics());
    const uint64_t summary_offset_start =
        static_cast<uint64_t>(file_.tellp());
    WriteRecord(kFooter,
                EncodeFooter(summary_start, summary_offset_start, summary_crc));
    file_.write(kMagic, 8);
    file_.flush();
    const bool ok = static_cast<bool>(file_);
    file_.close();
    channels_.clear();
    channels_written_.clear();
    schemas_written_.clear();
    metadata_records_.clear();
    message_count_ = 0;
    message_start_ = 0;
    message_end_ = 0;
    metadata_count_ = 0;
    data_crc_ = 0;
    next_schema_ = 1;
    next_channel_ = 1;
    return ok;
}

std::vector<McapMessage> RecoverMcap(const std::string& path) {
    return RecoverMcapWithStats(path, nullptr);
}

std::vector<McapMessage> RecoverMcapWithStats(const std::string& path,
                                              McapRecoveryStats* stats) {
    McapRecoveryStats local;
    McapRecoveryStats* st = stats != nullptr ? stats : &local;
    *st = McapRecoveryStats{};
    std::ifstream in(path, std::ios::binary | std::ios::ate);
    std::vector<McapMessage> out;
    if (!in) {
        return out;
    }
    const std::streamoff total_size = in.tellg();
    if (total_size < 8) {
        st->truncated_tail = true;
        return out;
    }
    in.seekg(0, std::ios::beg);
    std::array<char, 8> magic{};
    in.read(magic.data(), 8);
    if (in.gcount() != 8 || std::memcmp(magic.data(), kMagic, 8) != 0) {
        st->truncated_tail = true;
        return out;
    }

    struct Ch {
        std::string topic;
        std::string schema;
    };
    std::unordered_map<uint16_t, Ch> channels;
    std::unordered_map<uint16_t, std::string> schemas;
    uint32_t running_crc = 0;

    while (in) {
        uint8_t opcode = 0;
        in.read(reinterpret_cast<char*>(&opcode), 1);
        if (in.gcount() != 1) {
            break;
        }
        std::array<char, 8> lenb{};
        in.read(lenb.data(), 8);
        if (in.gcount() != 8) {
            st->truncated_tail = true;
            break;
        }
        const uint64_t len = ReadU64(lenb.data());
        const std::streamoff pos = in.tellg();
        if (pos < 0 || len > static_cast<uint64_t>(total_size - pos)) {
            st->truncated_tail = true;
            break;
        }
        std::string data(static_cast<size_t>(len), '\0');
        in.read(data.data(), static_cast<std::streamsize>(len));
        if (static_cast<uint64_t>(in.gcount()) != len) {
            st->truncated_tail = true;
            break;
        }
        if (opcode == kDataEnd) {
            st->has_data_end = true;
            if (data.size() >= 4) {
                const uint32_t expected_crc = ReadU32(data.data());
                if (expected_crc != 0) {
                    st->crc_checked = true;
                    st->crc_ok = (running_crc == expected_crc);
                }
            }
            break;
        }
        if (opcode == kFooter) {
            break;
        }
        running_crc = Crc32Update(running_crc, &opcode, 1);
        running_crc = Crc32Update(running_crc, lenb.data(), 8);
        running_crc = Crc32Update(running_crc, data.data(), data.size());
        auto HandleRecord = [&](uint8_t op, const char* rec_data,
                                size_t rec_size) {
            if (op == kSchema) {
                if (rec_size < 2) {
                    return;
                }
                const uint16_t id = ReadU16(rec_data);
                size_t off = 2;
                std::string name;
                std::string enc;
                std::string sdata;
                if (!ReadString(rec_data, rec_size, &off, &name) ||
                    !ReadString(rec_data, rec_size, &off, &enc) ||
                    !ReadString(rec_data, rec_size, &off, &sdata)) {
                    return;
                }
                schemas[id] = name;
            } else if (op == kChannel) {
                if (rec_size < 4) {
                    return;
                }
                const uint16_t cid = ReadU16(rec_data);
                const uint16_t sid = ReadU16(rec_data + 2);
                size_t off = 4;
                std::string topic;
                std::string enc;
                if (!ReadString(rec_data, rec_size, &off, &topic) ||
                    !ReadString(rec_data, rec_size, &off, &enc)) {
                    return;
                }
                channels[cid] = Ch{topic, schemas[sid]};
            } else if (op == kMessage) {
                if (rec_size < 2 + 4 + 8 + 8) {
                    return;
                }
                const uint16_t cid = ReadU16(rec_data);
                McapMessage msg;
                msg.sequence = ReadU32(rec_data + 2);
                msg.log_time_ns = ReadU64(rec_data + 6);
                msg.publish_time_ns = ReadU64(rec_data + 14);
                msg.payload.assign(rec_data + 22, rec_size - 22);
                auto it = channels.find(cid);
                if (it != channels.end()) {
                    msg.topic = it->second.topic;
                    msg.schema_name = it->second.schema;
                }
                msg.encoding = "protobuf";
                out.push_back(std::move(msg));
            }
        };

        if (opcode == kChunk) {
            if (data.size() < 28 + 4 + 8) {
                continue;
            }
            const uint64_t uncompressed_size = ReadU64(data.data() + 16);
            const uint32_t uncompressed_crc = ReadU32(data.data() + 24);
            size_t off = 28;
            std::string compression;
            if (!ReadString(data.data(), data.size(), &off, &compression) ||
                off + 8 > data.size()) {
                continue;
            }
            const uint64_t rec_len = ReadU64(data.data() + off);
            off += 8;
            if (rec_len > data.size() - off) {
                st->truncated_tail = true;
                continue;
            }
            std::string raw;
            if (compression.empty()) {
                raw.assign(data.data() + off, static_cast<size_t>(rec_len));
            } else if (compression == "zstd") {
#ifdef AUTOLOOP_WITH_ZSTD
                if (uncompressed_size > 256ULL * 1024 * 1024) {
                    st->crc_ok = false;
                    continue;
                }
                raw.resize(static_cast<size_t>(uncompressed_size));
                const size_t dsize = ZSTD_decompress(
                    raw.data(), raw.size(), data.data() + off,
                    static_cast<size_t>(rec_len));
                if (ZSTD_isError(dsize)) {
                    st->crc_checked = true;
                    st->crc_ok = false;
                    continue;
                }
                raw.resize(dsize);
#else
                continue;
#endif
            } else {
                continue;
            }
            if (uncompressed_crc != 0) {
                const uint32_t actual =
                    Crc32Update(0, raw.data(), raw.size());
                st->crc_checked = true;
                if (actual != uncompressed_crc) {
                    st->crc_ok = false;
                    continue;
                }
            }
            size_t roff = 0;
            while (roff + 9 <= raw.size()) {
                const uint8_t iop = static_cast<uint8_t>(raw[roff]);
                const uint64_t ilen = ReadU64(raw.data() + roff + 1);
                roff += 9;
                if (ilen > raw.size() - roff) {
                    break;
                }
                HandleRecord(iop, raw.data() + roff, static_cast<size_t>(ilen));
                roff += static_cast<size_t>(ilen);
            }
        } else {
            HandleRecord(opcode, data.data(), data.size());
        }
    }
    st->messages = out.size();
    return out;
}

std::unordered_map<std::string, std::string> ReadMcapMetadata(
    const std::string& path, const std::string& metadata_name) {
    std::unordered_map<std::string, std::string> result;
    std::ifstream in(path, std::ios::binary | std::ios::ate);
    if (!in) {
        return result;
    }
    const std::streamoff total_size = in.tellg();
    if (total_size < 8) {
        return result;
    }
    in.seekg(0, std::ios::beg);
    std::array<char, 8> magic{};
    in.read(magic.data(), 8);
    if (in.gcount() != 8 || std::memcmp(magic.data(), kMagic, 8) != 0) {
        return result;
    }
    while (in) {
        uint8_t opcode = 0;
        in.read(reinterpret_cast<char*>(&opcode), 1);
        if (in.gcount() != 1) {
            break;
        }
        std::array<char, 8> lenb{};
        in.read(lenb.data(), 8);
        if (in.gcount() != 8) {
            break;
        }
        const uint64_t len = ReadU64(lenb.data());
        const std::streamoff pos = in.tellg();
        if (pos < 0 || len > static_cast<uint64_t>(total_size - pos)) {
            break;
        }
        if (opcode == kMetadata) {
            std::string data(static_cast<size_t>(len), '\0');
            in.read(data.data(), static_cast<std::streamsize>(len));
            if (static_cast<uint64_t>(in.gcount()) != len) {
                break;
            }
            size_t off = 0;
            std::string name;
            if (!ReadString(data.data(), data.size(), &off, &name) ||
                name != metadata_name) {
                continue;
            }
            if (off + 4 > data.size()) {
                continue;
            }
            const uint32_t count = ReadU32(data.data() + off);
            off += 4;
            for (uint32_t i = 0; i < count; ++i) {
                std::string k;
                std::string v;
                if (!ReadString(data.data(), data.size(), &off, &k) ||
                    !ReadString(data.data(), data.size(), &off, &v)) {
                    break;
                }
                result[std::move(k)] = std::move(v);
            }
            return result;
        }
        if (opcode == kDataEnd || opcode == kFooter) {
            break;
        }
        in.seekg(static_cast<std::streamoff>(len), std::ios::cur);
    }
    return result;
}

}  // namespace recorder
}  // namespace robot
}  // namespace autoloop
