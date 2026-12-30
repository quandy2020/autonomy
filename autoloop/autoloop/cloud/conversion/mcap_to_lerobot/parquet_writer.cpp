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
 * @file parquet_writer.cpp
 * @brief LeRobot v2.1 episode frame writer emitting numeric state/action tensors + provenance.
 */

#include "cloud/conversion/mcap_to_lerobot/parquet_writer.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <set>
#include <sstream>

#include "cloud/conversion/mcap_to_lerobot/lerobot_layout.hpp"
#include "common/base/json_util.hpp"
#include "common/base/path_util.hpp"

namespace autoloop {
namespace cloud {
namespace {

bool AtomicWriteFile(const std::string& path, const std::string& content) {
    const std::string tmp = path + ".tmp";
    if (!common::WriteFile(tmp, content)) {
        return false;
    }
    std::error_code ec;
    std::filesystem::rename(tmp, path, ec);
    if (ec) {
        std::filesystem::remove(tmp, ec);
        return false;
    }
    return true;
}

// ============================================================================
// Pure C++20 Apache Parquet v1 Binary Writer & Thrift Compact Protocol Codec
// (PAR1 magic, TCompactProtocol FileMetaData + PageHeader, PLAIN column pages)
// ============================================================================

enum class PqType : int32_t {
    kBoolean = 0,
    kInt64 = 2,
    kDouble = 5,
    kByteArray = 6,
};

// Thrift Compact Protocol type IDs.
constexpr uint8_t kCtI32 = 5;
constexpr uint8_t kCtI64 = 6;
constexpr uint8_t kCtBinary = 8;
constexpr uint8_t kCtList = 9;
constexpr uint8_t kCtStruct = 12;

class CompactWriter {
public:
    void WriteVarint(uint64_t v) {
        while (v >= 0x80ULL) {
            buf_.push_back(static_cast<char>((v & 0x7FULL) | 0x80ULL));
            v >>= 7U;
        }
        buf_.push_back(static_cast<char>(v));
    }

    void WriteZigZag32(int32_t n) {
        const uint32_t zz =
            (static_cast<uint32_t>(n) << 1U) ^ static_cast<uint32_t>(n >> 31);
        WriteVarint(zz);
    }

    void WriteZigZag64(int64_t n) {
        const uint64_t zz =
            (static_cast<uint64_t>(n) << 1U) ^ static_cast<uint64_t>(n >> 63);
        WriteVarint(zz);
    }

    void WriteFieldHeader(int16_t field_id, uint8_t type, int16_t* last_id) {
        const int16_t delta = static_cast<int16_t>(field_id - *last_id);
        if (delta > 0 && delta <= 15) {
            buf_.push_back(
                static_cast<char>((static_cast<uint8_t>(delta) << 4U) | type));
        } else {
            buf_.push_back(static_cast<char>(type));
            WriteZigZag32(field_id);
        }
        *last_id = field_id;
    }

    void WriteFieldI32(int16_t field_id, int32_t val, int16_t* last_id) {
        WriteFieldHeader(field_id, kCtI32, last_id);
        WriteZigZag32(val);
    }

    void WriteFieldI64(int16_t field_id, int64_t val, int16_t* last_id) {
        WriteFieldHeader(field_id, kCtI64, last_id);
        WriteZigZag64(val);
    }

    void WriteFieldString(int16_t field_id, const std::string& s,
                          int16_t* last_id) {
        WriteFieldHeader(field_id, kCtBinary, last_id);
        WriteStringRaw(s);
    }

    void WriteStringRaw(const std::string& s) {
        WriteVarint(s.size());
        buf_.append(s);
    }

    void WriteListHeader(uint8_t elem_type, size_t size) {
        if (size < 15U) {
            buf_.push_back(static_cast<char>(
                (static_cast<uint8_t>(size) << 4U) | elem_type));
        } else {
            buf_.push_back(static_cast<char>(0xF0U | elem_type));
            WriteVarint(size);
        }
    }

    void WriteStructStop() { buf_.push_back(0x00); }

    const std::string& str() const { return buf_; }

private:
    std::string buf_;
};

class CompactReader {
public:
    CompactReader(const uint8_t* data, size_t len) : data_(data), len_(len) {}

    bool ReadByte(uint8_t* out) {
        if (pos_ >= len_) return false;
        *out = data_[pos_++];
        return true;
    }

    bool ReadVarint(uint64_t* out) {
        uint64_t res = 0;
        uint32_t shift = 0;
        while (shift < 64U) {
            uint8_t b = 0;
            if (!ReadByte(&b)) return false;
            res |= static_cast<uint64_t>(b & 0x7FU) << shift;
            if ((b & 0x80U) == 0) {
                *out = res;
                return true;
            }
            shift += 7U;
        }
        return false;
    }

    bool ReadZigZag32(int32_t* out) {
        uint64_t v = 0;
        if (!ReadVarint(&v)) return false;
        const uint32_t u = static_cast<uint32_t>(v);
        *out = static_cast<int32_t>((u >> 1U) ^ -static_cast<int32_t>(u & 1U));
        return true;
    }

    bool ReadZigZag64(int64_t* out) {
        uint64_t v = 0;
        if (!ReadVarint(&v)) return false;
        *out = static_cast<int64_t>((v >> 1U) ^ -static_cast<int64_t>(v & 1U));
        return true;
    }

    bool ReadString(std::string* out) {
        uint64_t n = 0;
        if (!ReadVarint(&n) || pos_ + n > len_) return false;
        out->assign(reinterpret_cast<const char*>(data_ + pos_),
                    static_cast<size_t>(n));
        pos_ += static_cast<size_t>(n);
        return true;
    }

    bool ReadFieldHeader(int16_t* field_id, uint8_t* type, int16_t* last_id) {
        uint8_t b = 0;
        if (!ReadByte(&b)) return false;
        if (b == 0) {
            *type = 0;
            return true;
        }
        const uint8_t delta = b >> 4U;
        *type = b & 0x0FU;
        if (delta != 0) {
            *field_id = static_cast<int16_t>(*last_id + delta);
        } else {
            int32_t fid = 0;
            if (!ReadZigZag32(&fid)) return false;
            *field_id = static_cast<int16_t>(fid);
        }
        *last_id = *field_id;
        return true;
    }

    bool ReadListHeader(uint8_t* elem_type, size_t* size) {
        uint8_t b = 0;
        if (!ReadByte(&b)) return false;
        *elem_type = b & 0x0FU;
        const uint8_t sz = b >> 4U;
        if (sz < 15U) {
            *size = sz;
            return true;
        }
        uint64_t big = 0;
        if (!ReadVarint(&big)) return false;
        *size = static_cast<size_t>(big);
        return true;
    }

    bool SkipValue(uint8_t type) {
        switch (type) {
            case 1:
            case 2:
                return true;  // Compact boolean true/false encoded in header.
            case 3: {
                uint8_t b = 0;
                return ReadByte(&b);
            }
            case 4:
            case 5:
            case 6: {
                uint64_t v = 0;
                return ReadVarint(&v);
            }
            case 7: {  // Double (8 bytes)
                if (pos_ + 8U > len_) return false;
                pos_ += 8U;
                return true;
            }
            case 8: {  // Binary/String
                uint64_t n = 0;
                if (!ReadVarint(&n) || pos_ + n > len_) return false;
                pos_ += static_cast<size_t>(n);
                return true;
            }
            case 9:
            case 10: {  // List/Set
                uint8_t et = 0;
                size_t sz = 0;
                if (!ReadListHeader(&et, &sz)) return false;
                for (size_t i = 0; i < sz; ++i) {
                    if (!SkipValue(et)) return false;
                }
                return true;
            }
            case 11: {  // Map
                uint64_t sz = 0;
                if (!ReadVarint(&sz)) return false;
                if (sz == 0) return true;
                uint8_t kv = 0;
                if (!ReadByte(&kv)) return false;
                for (uint64_t i = 0; i < sz; ++i) {
                    if (!SkipValue(kv >> 4U) || !SkipValue(kv & 0x0FU)) {
                        return false;
                    }
                }
                return true;
            }
            case 12: {  // Struct
                int16_t last = 0;
                while (true) {
                    int16_t fid = 0;
                    uint8_t ft = 0;
                    if (!ReadFieldHeader(&fid, &ft, &last)) return false;
                    if (ft == 0) return true;
                    if (!SkipValue(ft)) return false;
                }
            }
            default:
                return false;
        }
    }

private:
    const uint8_t* data_{nullptr};
    size_t len_{0};
    size_t pos_{0};
};

struct ParquetColumnData {
    std::string name;
    PqType type{PqType::kInt64};
    bool is_utf8{false};
    std::string plain_bytes;  ///< PLAIN-encoded values for REQUIRED column.
};

void AppendLe32(std::string* dst, uint32_t v) {
    char b[4] = {
        static_cast<char>(v & 0xFFU),
        static_cast<char>((v >> 8U) & 0xFFU),
        static_cast<char>((v >> 16U) & 0xFFU),
        static_cast<char>((v >> 24U) & 0xFFU),
    };
    dst->append(b, 4);
}

void AppendLe64(std::string* dst, uint64_t v) {
    char b[8];
    for (int i = 0; i < 8; ++i) {
        b[i] = static_cast<char>((v >> (i * 8)) & 0xFFU);
    }
    dst->append(b, 8);
}

std::string EncodeDataPageHeader(int32_t num_values, int32_t page_bytes) {
    CompactWriter w;
    int16_t last = 0;
    w.WriteFieldI32(1, 0, &last);           // PageType::DATA_PAGE = 0
    w.WriteFieldI32(2, page_bytes, &last);  // uncompressed_page_size
    w.WriteFieldI32(3, page_bytes, &last);  // compressed_page_size
    w.WriteFieldHeader(5, kCtStruct, &last);
    {
        int16_t dlast = 0;
        w.WriteFieldI32(1, num_values, &dlast);  // num_values
        w.WriteFieldI32(2, 0, &dlast);           // Encoding::PLAIN = 0
        w.WriteFieldI32(3, 3, &dlast);           // def_level_encoding = RLE(3)
        w.WriteFieldI32(4, 3, &dlast);           // rep_level_encoding = RLE(3)
        w.WriteStructStop();
    }
    w.WriteStructStop();
    return w.str();
}

std::string BuildParquetBinary(const std::string& episode_id,
                               const std::string& robot_id,
                               const std::string& content_sha256,
                               const std::vector<LeRobotFrame>& frames) {
    const int64_t num_rows = static_cast<int64_t>(frames.size());
    std::vector<ParquetColumnData> cols;

    auto AddI64Col = [&](const std::string& name, auto getter) {
        ParquetColumnData c{name, PqType::kInt64, false, {}};
        c.plain_bytes.reserve(frames.size() * 8U);
        for (size_t i = 0; i < frames.size(); ++i) {
            AppendLe64(&c.plain_bytes, static_cast<uint64_t>(getter(i)));
        }
        cols.push_back(std::move(c));
    };
    auto AddDoubleCol = [&](const std::string& name, auto getter) {
        ParquetColumnData c{name, PqType::kDouble, false, {}};
        c.plain_bytes.reserve(frames.size() * 8U);
        for (size_t i = 0; i < frames.size(); ++i) {
            double v = getter(i);
            if (!std::isfinite(v)) v = 0.0;
            uint64_t bits = 0;
            std::memcpy(&bits, &v, sizeof(bits));
            AppendLe64(&c.plain_bytes, bits);
        }
        cols.push_back(std::move(c));
    };
    auto AddBoolCol = [&](const std::string& name, auto getter) {
        ParquetColumnData c{name, PqType::kBoolean, false, {}};
        const size_t nbytes = (frames.size() + 7U) / 8U;
        c.plain_bytes.assign(nbytes, '\0');
        for (size_t i = 0; i < frames.size(); ++i) {
            if (getter(i)) {
                c.plain_bytes[i / 8U] = static_cast<char>(
                    static_cast<uint8_t>(c.plain_bytes[i / 8U]) |
                    (1U << (i % 8U)));
            }
        }
        cols.push_back(std::move(c));
    };
    auto AddStrCol = [&](const std::string& name, auto getter) {
        ParquetColumnData c{name, PqType::kByteArray, true, {}};
        for (size_t i = 0; i < frames.size(); ++i) {
            const std::string s = getter(i);
            AppendLe32(&c.plain_bytes, static_cast<uint32_t>(s.size()));
            c.plain_bytes.append(s);
        }
        cols.push_back(std::move(c));
    };

    AddI64Col("frame_index", [&](size_t i) { return frames[i].frame_index; });
    AddI64Col("episode_index",
              [&](size_t i) { return frames[i].episode_index; });
    AddI64Col("index", [&](size_t i) { return static_cast<int64_t>(i); });
    AddI64Col("task_index", [&](size_t) { return int64_t{0}; });
    AddDoubleCol("timestamp",
                 [&](size_t i) { return frames[i].timestamp_sec; });
    AddBoolCol("next.done",
               [&](size_t i) { return i + 1U == frames.size(); });
    AddStrCol("episode_id", [&](size_t) { return episode_id; });
    AddStrCol("robot_id", [&](size_t) { return robot_id; });
    AddStrCol("content_sha256", [&](size_t) { return content_sha256; });

    // Discover deterministic max vector length per numeric feature across frames.
    std::map<std::string, size_t> num_dims;
    for (const auto& f : frames) {
        for (const auto& [k, vec] : f.numeric_features) {
            num_dims[k] = std::max(num_dims[k], vec.size());
        }
    }
    for (const auto& [feat, dim] : num_dims) {
        for (size_t d = 0; d < dim; ++d) {
            AddDoubleCol(feat + "." + std::to_string(d), [&](size_t i) {
                auto it = frames[i].numeric_features.find(feat);
                if (it == frames[i].numeric_features.end() ||
                    d >= it->second.size()) {
                    return 0.0;
                }
                return it->second[d];
            });
        }
    }

    // Write PAR1 magic + all column chunks (DataPage header + PLAIN payload).
    std::string file;
    file.append("PAR1", 4);

    struct ChunkLoc {
        int64_t offset{0};
        int64_t total_size{0};
    };
    std::vector<ChunkLoc> locs;
    locs.reserve(cols.size());
    int64_t row_group_bytes = 0;

    for (const auto& col : cols) {
        const int64_t off = static_cast<int64_t>(file.size());
        const std::string phdr = EncodeDataPageHeader(
            static_cast<int32_t>(num_rows),
            static_cast<int32_t>(col.plain_bytes.size()));
        file.append(phdr);
        file.append(col.plain_bytes);
        const int64_t sz = static_cast<int64_t>(phdr.size() +
                                                col.plain_bytes.size());
        locs.push_back({off, sz});
        row_group_bytes += sz;
    }

    // Encode Thrift Compact FileMetaData.
    CompactWriter meta;
    int16_t mlast = 0;
    meta.WriteFieldI32(1, 1, &mlast);  // version = 1
    meta.WriteFieldHeader(2, kCtList, &mlast);
    meta.WriteListHeader(kCtStruct, cols.size() + 1U);
    {
        // Root SchemaElement.
        int16_t slast = 0;
        meta.WriteFieldString(4, "autoloop_lerobot", &slast);
        meta.WriteFieldI32(5, static_cast<int32_t>(cols.size()), &slast);
        meta.WriteStructStop();
    }
    for (const auto& col : cols) {
        int16_t slast = 0;
        meta.WriteFieldI32(1, static_cast<int32_t>(col.type), &slast);
        meta.WriteFieldI32(3, 0, &slast);  // FieldRepetitionType::REQUIRED = 0
        meta.WriteFieldString(4, col.name, &slast);
        if (col.is_utf8) {
            meta.WriteFieldI32(6, 0, &slast);  // ConvertedType::UTF8 = 0
        }
        meta.WriteStructStop();
    }
    meta.WriteFieldI64(3, num_rows, &mlast);  // num_rows
    meta.WriteFieldHeader(4, kCtList, &mlast);
    meta.WriteListHeader(kCtStruct, 1U);  // 1 RowGroup
    {
        int16_t rglast = 0;
        meta.WriteFieldHeader(1, kCtList, &rglast);
        meta.WriteListHeader(kCtStruct, cols.size());
        for (size_t i = 0; i < cols.size(); ++i) {
            int16_t cclast = 0;
            meta.WriteFieldI64(2, locs[i].offset, &cclast);  // file_offset
            meta.WriteFieldHeader(3, kCtStruct, &cclast);    // meta_data
            {
                int16_t cmlast = 0;
                meta.WriteFieldI32(1, static_cast<int32_t>(cols[i].type),
                                   &cmlast);
                meta.WriteFieldHeader(2, kCtList, &cmlast);  // encodings
                meta.WriteListHeader(kCtI32, 1U);
                meta.WriteZigZag32(0);  // PLAIN
                meta.WriteFieldHeader(3, kCtList, &cmlast);  // path_in_schema
                meta.WriteListHeader(kCtBinary, 1U);
                meta.WriteStringRaw(cols[i].name);
                meta.WriteFieldI32(4, 0, &cmlast);  // codec = UNCOMPRESSED(0)
                meta.WriteFieldI64(5, num_rows, &cmlast);
                meta.WriteFieldI64(6, locs[i].total_size, &cmlast);
                meta.WriteFieldI64(7, locs[i].total_size, &cmlast);
                meta.WriteFieldI64(9, locs[i].offset, &cmlast);
                meta.WriteStructStop();
            }
            meta.WriteStructStop();
        }
        meta.WriteFieldI64(2, row_group_bytes, &rglast);
        meta.WriteFieldI64(3, num_rows, &rglast);
        meta.WriteStructStop();
    }
    meta.WriteFieldString(6, "autoloop-parquet-cpp20", &mlast);
    meta.WriteStructStop();

    const std::string& footer = meta.str();
    file.append(footer);
    AppendLe32(&file, static_cast<uint32_t>(footer.size()));
    file.append("PAR1", 4);
    return file;
}

}  // namespace

common::Status ParquetWriter::InspectParquetFile(
    const std::string& parquet_path, ParquetFileSummary* summary) {
    if (parquet_path.empty() || summary == nullptr) {
        return common::Status::Error("invalid parquet inspect args");
    }
    std::string bytes;
    if (!common::ReadFile(parquet_path, &bytes)) {
        return common::Status::Error("read parquet file failed");
    }
    if (bytes.size() < 12U || bytes.compare(0, 4, "PAR1") != 0 ||
        bytes.compare(bytes.size() - 4U, 4, "PAR1") != 0) {
        return common::Status::Error("invalid PAR1 parquet magic");
    }
    const uint8_t* fl =
        reinterpret_cast<const uint8_t*>(bytes.data() + bytes.size() - 8U);
    const uint32_t footer_len = static_cast<uint32_t>(fl[0]) |
                                (static_cast<uint32_t>(fl[1]) << 8U) |
                                (static_cast<uint32_t>(fl[2]) << 16U) |
                                (static_cast<uint32_t>(fl[3]) << 24U);
    if (footer_len == 0 || footer_len + 12U > bytes.size()) {
        return common::Status::Error("invalid parquet footer length");
    }
    const uint8_t* fptr = reinterpret_cast<const uint8_t*>(
        bytes.data() + bytes.size() - 8U - footer_len);
    CompactReader r(fptr, footer_len);
    *summary = ParquetFileSummary{};
    int16_t last = 0;
    while (true) {
        int16_t fid = 0;
        uint8_t ft = 0;
        if (!r.ReadFieldHeader(&fid, &ft, &last)) {
            return common::Status::Error("corrupt parquet metadata header");
        }
        if (ft == 0) break;
        if (fid == 1 && ft == kCtI32) {
            if (!r.ReadZigZag32(&summary->version)) {
                return common::Status::Error("bad parquet version");
            }
        } else if (fid == 2 && ft == kCtList) {
            uint8_t et = 0;
            size_t sz = 0;
            if (!r.ReadListHeader(&et, &sz) || et != kCtStruct) {
                return common::Status::Error("bad parquet schema list");
            }
            for (size_t i = 0; i < sz; ++i) {
                int16_t slast = 0;
                std::string col_name;
                bool has_type = false;
                while (true) {
                    int16_t sfid = 0;
                    uint8_t sft = 0;
                    if (!r.ReadFieldHeader(&sfid, &sft, &slast)) {
                        return common::Status::Error("bad schema elem");
                    }
                    if (sft == 0) break;
                    if (sfid == 1 && sft == kCtI32) {
                        int32_t t = 0;
                        if (!r.ReadZigZag32(&t)) {
                            return common::Status::Error("bad schema type");
                        }
                        has_type = true;
                    } else if (sfid == 4 && sft == kCtBinary) {
                        if (!r.ReadString(&col_name)) {
                            return common::Status::Error("bad schema name");
                        }
                    } else if (!r.SkipValue(sft)) {
                        return common::Status::Error("skip schema field");
                    }
                }
                if (has_type && !col_name.empty()) {
                    summary->column_names.push_back(std::move(col_name));
                }
            }
        } else if (fid == 3 && ft == kCtI64) {
            if (!r.ReadZigZag64(&summary->num_rows)) {
                return common::Status::Error("bad num_rows");
            }
        } else if (fid == 6 && ft == kCtBinary) {
            if (!r.ReadString(&summary->created_by)) {
                return common::Status::Error("bad created_by");
            }
        } else if (!r.SkipValue(ft)) {
            return common::Status::Error("skip metadata field");
        }
    }
    if (summary->version <= 0 || summary->column_names.empty()) {
        return common::Status::Error("incomplete parquet metadata");
    }
    return common::Status::OK();
}

common::Status ParquetWriter::Init() {
    ok_ = true;
    return common::Status::OK();
}

common::Status ParquetWriter::WriteEpisode(
    const std::string& out_dir, const std::string& episode_id,
    const std::string& robot_id, const std::string& content_sha256, double fps,
    const std::vector<LeRobotFrame>& frames) {
    if (out_dir.empty() || episode_id.empty() || robot_id.empty() ||
        content_sha256.empty()) {
        return common::Status::Error("missing provenance or out_dir");
    }
    const std::string meta_dir = LeRobotMetaDir(out_dir);
    const std::string chunk_dir =
        common::JoinPath(LeRobotDataDir(out_dir), "chunk-000");
    if (!common::EnsureDirectory(meta_dir) ||
        !common::EnsureDirectory(chunk_dir)) {
        return common::Status::Error("mkdir lerobot dirs");
    }

    const double effective_fps = fps > 0.0 ? fps : 10.0;
    std::ostringstream info;
    info << "{\n"
         << "  \"codebase_version\": \"v2.1\",\n"
         << "  \"robot_type\": \"autonomy\",\n"
         << "  \"episode_id\": " << common::JsonString(episode_id) << ",\n"
         << "  \"robot_id\": " << common::JsonString(robot_id) << ",\n"
         << "  \"content_sha256\": " << common::JsonString(content_sha256)
         << ",\n"
         << "  \"fps\": " << effective_fps << ",\n"
         << "  \"total_episodes\": 1,\n"
         << "  \"total_frames\": " << frames.size() << ",\n"
         << "  \"features\": {\n"
         << "    \"observation.state\": {\"dtype\": \"float32\", \"shape\": [5]},\n"
         << "    \"action\": {\"dtype\": \"float32\", \"shape\": [2]},\n"
         << "    \"observation.imu\": {\"dtype\": \"float32\", \"shape\": [6]},\n"
         << "    \"observation.lidar_summary\": {\"dtype\": \"float32\", \"shape\": [6]}\n"
         << "  }\n"
         << "}\n";
    if (!AtomicWriteFile(common::JoinPath(meta_dir, "info.json"), info.str())) {
        return common::Status::Error("write info.json");
    }

    std::ostringstream ep;
    ep << "{\"episode_index\":0,\"episode_id\":"
       << common::JsonString(episode_id)
       << ",\"robot_id\":" << common::JsonString(robot_id)
       << ",\"content_sha256\":" << common::JsonString(content_sha256)
       << ",\"length\":" << frames.size() << ",\"tasks\":[\"navigate\"]}\n";
    if (!AtomicWriteFile(common::JoinPath(meta_dir, "episodes.jsonl"),
                         ep.str())) {
        return common::Status::Error("write episodes.jsonl");
    }
    if (!AtomicWriteFile(common::JoinPath(meta_dir, "tasks.jsonl"),
                         "{\"task_index\":0,\"task\":\"navigate\"}\n")) {
        return common::Status::Error("write tasks.jsonl");
    }

    std::ostringstream rows;
    rows << std::setprecision(9);
    for (size_t i = 0; i < frames.size(); ++i) {
        const auto& f = frames[i];
        rows << "{\"frame_index\":" << f.frame_index
             << ",\"episode_index\":" << f.episode_index
             << ",\"index\":" << i
             << ",\"task_index\":0"
             << ",\"timestamp\":" << f.timestamp_sec
             << ",\"next.done\":" << (i + 1 == frames.size() ? "true" : "false")
             << ",\"episode_id\":" << common::JsonString(episode_id)
             << ",\"robot_id\":" << common::JsonString(robot_id)
             << ",\"content_sha256\":" << common::JsonString(content_sha256);
        for (const auto& [k, vec] : f.numeric_features) {
            rows << "," << common::JsonString(k) << ":[";
            for (size_t j = 0; j < vec.size(); ++j) {
                if (j > 0) rows << ",";
                const double val = std::isfinite(vec[j]) ? vec[j] : 0.0;
                rows << val;
            }
            rows << "]";
        }
        for (const auto& [k, v] : f.features) {
            rows << "," << common::JsonString(k) << ":"
                 << common::JsonString(v);
        }
        rows << "}\n";
    }
    if (!AtomicWriteFile(common::JoinPath(chunk_dir, "episode_000000.jsonl"),
                         rows.str())) {
        return common::Status::Error("write episode jsonl");
    }
    const std::string pq_bytes =
        BuildParquetBinary(episode_id, robot_id, content_sha256, frames);
    if (!AtomicWriteFile(common::JoinPath(chunk_dir, "episode_000000.parquet"),
                         pq_bytes)) {
        return common::Status::Error("write episode parquet");
    }
    ok_ = true;
    return common::Status::OK();
}

}  // namespace cloud
}  // namespace autoloop
