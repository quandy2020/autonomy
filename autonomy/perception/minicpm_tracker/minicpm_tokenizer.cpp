/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#include "autonomy/perception/minicpm_tracker/minicpm_tokenizer.hpp"

#include <algorithm>
#include <cstdint>
#include <fstream>
#include <limits>

namespace autonomy {
namespace perception {
namespace minicpm {
namespace {

std::string Marker() {
    return std::string({static_cast<char>(0xE2), static_cast<char>(0x96),
                        static_cast<char>(0x81)});
}

std::vector<std::string> Utf8Chars(const std::string& text) {
    std::vector<std::string> out;
    size_t i = 0;
    while (i < text.size()) {
        const unsigned char c = static_cast<unsigned char>(text[i]);
        size_t len = 1;
        if ((c & 0x80) == 0x00) {
            len = 1;
        } else if ((c & 0xE0) == 0xC0) {
            len = 2;
        } else if ((c & 0xF0) == 0xE0) {
            len = 3;
        } else if ((c & 0xF8) == 0xF0) {
            len = 4;
        }
        if (i + len > text.size()) len = 1;
        out.push_back(text.substr(i, len));
        i += len;
    }
    return out;
}

std::string ByteToken(unsigned char byte) {
    static const char* kHex = "0123456789ABCDEF";
    std::string token = "<0x";
    token.push_back(kHex[byte >> 4]);
    token.push_back(kHex[byte & 0x0F]);
    token.push_back('>');
    return token;
}

bool ReadInt(std::ifstream& stream, int32_t* value) {
    stream.read(reinterpret_cast<char*>(value), sizeof(int32_t));
    return stream.good();
}

bool ReadString(std::ifstream& stream, std::string* value) {
    int32_t size = 0;
    if (!ReadInt(stream, &size) || size < 0 || size > (1 << 20)) return false;
    value->resize(static_cast<size_t>(size));
    if (size == 0) return true;
    stream.read(&(*value)[0], size);
    return stream.good();
}

}  // namespace

bool MiniCpmTokenizer::Load(const std::string& path, std::string* error) {
    std::ifstream stream(path, std::ios::binary);
    if (!stream) {
        *error = "cannot open tokenizer binary: " + path;
        return false;
    }
    char magic[8] = {};
    stream.read(magic, sizeof(magic));
    if (std::string(magic, sizeof(magic)) != "MCPTOK01") {
        *error = "invalid tokenizer binary (magic mismatch): " + path;
        return false;
    }
    vocab_.clear();
    ranks_.clear();
    specials_.clear();

    int32_t count = 0;
    if (!ReadInt(stream, &count) || count <= 0) {
        *error = "invalid tokenizer vocab count";
        return false;
    }
    for (int32_t i = 0; i < count; ++i) {
        int32_t id = 0;
        std::string token;
        if (!ReadInt(stream, &id) || !ReadString(stream, &token)) {
            *error = "truncated tokenizer vocab";
            return false;
        }
        vocab_.emplace(std::move(token), id);
    }
    if (!ReadInt(stream, &count) || count < 0) {
        *error = "invalid tokenizer merge count";
        return false;
    }
    for (int32_t i = 0; i < count; ++i) {
        std::string left;
        std::string right;
        if (!ReadString(stream, &left) || !ReadString(stream, &right)) {
            *error = "truncated tokenizer merges";
            return false;
        }
        ranks_.emplace(left + " " + right, i);
    }
    if (!ReadInt(stream, &count) || count < 0) {
        *error = "invalid tokenizer special count";
        return false;
    }
    for (int32_t i = 0; i < count; ++i) {
        int32_t id = 0;
        std::string token;
        if (!ReadInt(stream, &id) || !ReadString(stream, &token)) {
            *error = "truncated tokenizer specials";
            return false;
        }
        specials_.emplace_back(token, id);
        vocab_.emplace(std::move(token), id);
    }
    int32_t bos = 1;
    if (!ReadInt(stream, &bos)) {
        *error = "truncated tokenizer bos id";
        return false;
    }
    bos_id_ = bos;
    std::sort(specials_.begin(), specials_.end(),
              [](const auto& a, const auto& b) {
                  return a.first.size() > b.first.size();
              });
    return true;
}

bool MiniCpmTokenizer::Encode(const std::string& text,
                              std::vector<int64_t>* ids,
                              std::string* error) const {
    if (ids == nullptr) {
        *error = "null output";
        return false;
    }
    ids->clear();

    std::vector<std::pair<bool, std::string>> segments;
    size_t cursor = 0;
    while (cursor < text.size()) {
        size_t best = std::string::npos;
        size_t best_len = 0;
        int best_id = -1;
        for (const auto& special : specials_) {
            const size_t pos = text.find(special.first, cursor);
            if (pos != std::string::npos &&
                (pos < best ||
                 (pos == best && special.first.size() > best_len))) {
                best = pos;
                best_len = special.first.size();
                best_id = special.second;
            }
        }
        if (best == std::string::npos) {
            segments.emplace_back(false, text.substr(cursor));
            break;
        }
        if (best > cursor) {
            segments.emplace_back(false, text.substr(cursor, best - cursor));
        }
        segments.emplace_back(true, text.substr(best, best_len));
        cursor = best + best_len;
    }

    for (const auto& segment : segments) {
        if (segment.first) {
            ids->push_back(vocab_.at(segment.second));
            continue;
        }
        std::string normalized = Marker();
        for (char c : segment.second) {
            if (c == ' ') {
                normalized += Marker();
            } else {
                normalized.push_back(c);
            }
        }
        std::vector<std::string> tokens;
        for (const auto& ch : Utf8Chars(normalized)) {
            const auto it = vocab_.find(ch);
            if (it != vocab_.end()) {
                tokens.push_back(ch);
                continue;
            }
            for (unsigned char byte : ch) {
                const std::string piece = ByteToken(byte);
                if (vocab_.find(piece) == vocab_.end()) {
                    *error = "byte token missing from vocab: " + piece;
                    return false;
                }
                tokens.push_back(piece);
            }
        }
        while (tokens.size() > 1) {
            int best_rank = std::numeric_limits<int>::max();
            size_t best_index = tokens.size();
            for (size_t i = 0; i + 1 < tokens.size(); ++i) {
                const auto it = ranks_.find(tokens[i] + " " + tokens[i + 1]);
                if (it != ranks_.end() && it->second < best_rank) {
                    best_rank = it->second;
                    best_index = i;
                }
            }
            if (best_index == tokens.size()) break;
            tokens[best_index] += tokens[best_index + 1];
            tokens.erase(tokens.begin() + static_cast<long>(best_index) + 1);
        }
        for (const auto& token : tokens) {
            const auto it = vocab_.find(token);
            if (it == vocab_.end()) {
                *error = "token missing from vocab: " + token;
                return false;
            }
            ids->push_back(it->second);
        }
    }
    ids->insert(ids->begin(), bos_id_);
    return true;
}

}  // namespace minicpm
}  // namespace perception
}  // namespace autonomy
