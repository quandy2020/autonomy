/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#ifndef AUTONOMY_PERCEPTION_MINICPM_TOKENIZER_HPP_
#define AUTONOMY_PERCEPTION_MINICPM_TOKENIZER_HPP_

#include <cstdint>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace autonomy {
namespace perception {
namespace minicpm {

// Llama-style byte-level BPE used by MiniCPM4 (<s> = 1).
class MiniCpmTokenizer {
public:
    bool Load(const std::string& tokenizer_path, std::string* error);

    bool Encode(const std::string& text, std::vector<int64_t>* ids,
                std::string* error) const;

    int vocab_size() const { return static_cast<int>(vocab_.size()); }
    size_t merges() const { return ranks_.size(); }
    int bos_id() const { return bos_id_; }

private:
    std::unordered_map<std::string, int> vocab_;
    std::unordered_map<std::string, int> ranks_;
    std::vector<std::pair<std::string, int>> specials_;
    int bos_id_ = 1;
};

}  // namespace minicpm
}  // namespace perception
}  // namespace autonomy

#endif  // AUTONOMY_PERCEPTION_MINICPM_TOKENIZER_HPP_
