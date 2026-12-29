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
 * @file upload.cpp
 * @brief Policy-gated atomic episode upload (P0-first, Wi-Fi/charging/budget, two-phase metadata).
 */

#include "robot/recorder/upload.hpp"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <vector>

#include "nlohmann/json.hpp"

#include "autolink/common/file.hpp"
#include "robot/recorder/hash_chain.hpp"

namespace autoloop {
namespace robot {
namespace recorder {
namespace {

bool IsSafeStem(const std::string& stem) {
    return !stem.empty() && stem.find('/') == std::string::npos &&
           stem.find('\\') == std::string::npos &&
           stem.find("..") == std::string::npos;
}

int PriorityRank(const std::string& p) {
    if (p == "PRIORITY_P0" || p == "P0") return 0;
    if (p == "PRIORITY_P1" || p == "P1") return 1;
    if (p == "PRIORITY_P2" || p == "P2") return 2;
    return 3;
}

uint64_t FileSizeOrZero(const std::string& path) {
    std::error_code ec;
    const auto sz = std::filesystem::file_size(path, ec);
    return ec ? 0ULL : static_cast<uint64_t>(sz);
}

void CopyIfExists(const std::string& src, const std::string& dest, int* copied,
                  int* failed, uint64_t* bytes_copied) {
    if (!autolink::common::PathExists(src)) {
        return;
    }
    const std::string tmp = dest + ".tmp";
    if (!autolink::common::CopyFile(src, tmp)) {
        std::error_code ec;
        std::filesystem::remove(tmp, ec);
        ++*failed;
        return;
    }
    std::error_code ec;
    std::filesystem::rename(tmp, dest, ec);
    if (ec) {
        std::filesystem::remove(tmp, ec);
        ++*failed;
        return;
    }
    ++*copied;
    if (bytes_copied != nullptr) {
        *bytes_copied += FileSizeOrZero(dest);
    }
}

struct PendingEpisode {
    std::string stem;
    int priority_rank{3};
    std::string expected_sha256;
};

std::string HexSha256File(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        return {};
    }
    std::ostringstream ss;
    ss << in.rdbuf();
    const std::string raw = Sha256(ss.str());
    static const char* kHex = "0123456789abcdef";
    std::string out(raw.size() * 2, '\0');
    for (size_t i = 0; i < raw.size(); ++i) {
        const auto b = static_cast<unsigned char>(raw[i]);
        out[i * 2] = kHex[b >> 4];
        out[i * 2 + 1] = kHex[b & 0xf];
    }
    return out;
}

}  // namespace

bool UploadEpisodes(const std::string& src_dir, const std::string& dest_dir,
                    UploadReport* report) {
    return UploadEpisodesWithPolicy(src_dir, dest_dir, UploadPolicy{}, report);
}

bool UploadEpisodesWithPolicy(const std::string& src_dir,
                              const std::string& dest_dir,
                              const UploadPolicy& policy,
                              UploadReport* report) {
    UploadReport local;
    UploadReport* out = report != nullptr ? report : &local;
    *out = UploadReport{};
    if (src_dir.empty() || dest_dir.empty()) {
        out->reason = "empty path";
        return false;
    }
    if (!autolink::common::DirectoryExists(src_dir)) {
        out->reason = "source missing";
        return false;
    }
    if (!autolink::common::EnsureDirectory(dest_dir)) {
        out->reason = "dest create failed";
        return false;
    }

    constexpr char kSuffix[] = ".manifest.json";
    std::vector<PendingEpisode> queue;
    for (const auto& name :
         autolink::common::ListSubPaths(src_dir, DT_REG)) {
        if (name.size() < sizeof(kSuffix) - 1 ||
            name.compare(name.size() - (sizeof(kSuffix) - 1),
                         sizeof(kSuffix) - 1, kSuffix) != 0) {
            continue;
        }
        const std::string path = src_dir + "/" + name;
        std::string content;
        if (!autolink::common::GetContent(path, &content)) {
            ++out->failed;
            continue;
        }
        auto j = nlohmann::json::parse(content, nullptr, false);
        if (j.is_discarded()) {
            ++out->failed;
            continue;
        }
        if (!j.value("upload", false) || !j.value("admitted", false)) {
            ++out->skipped;
            continue;
        }
        std::string stem = j.value("episode_id", "");
        if (stem.empty()) {
            stem = name.substr(0, name.size() - (sizeof(kSuffix) - 1));
        }
        if (!IsSafeStem(stem)) {
            ++out->failed;
            continue;
        }
        queue.push_back(
            {stem,
             PriorityRank(j.value("priority", std::string("PRIORITY_P3"))),
             j.value("content_sha256", std::string{})});
    }

    // Drain highest-priority episodes (P0 -> P1 -> P2 -> P3) first.
    std::stable_sort(queue.begin(), queue.end(),
                     [](const PendingEpisode& a, const PendingEpisode& b) {
                         return a.priority_rank < b.priority_rank;
                     });

    for (const auto& ep : queue) {
        const bool is_p0 = (ep.priority_rank == 0);
        const bool bypass = is_p0 && policy.p0_bypass_gate;
        if (!bypass) {
            if ((policy.require_wifi && !policy.wifi_connected) ||
                (policy.require_charging && !policy.charging)) {
                ++out->deferred;
                continue;
            }
            if (policy.max_bytes_budget > 0) {
                const uint64_t est_bytes =
                    (policy.metadata_only
                         ? 0ULL
                         : FileSizeOrZero(src_dir + "/" + ep.stem + ".mcap")) +
                    FileSizeOrZero(src_dir + "/" + ep.stem + ".sidecar.pb") +
                    FileSizeOrZero(src_dir + "/" + ep.stem + ".sidecar.json") +
                    FileSizeOrZero(src_dir + "/" + ep.stem + ".manifest.json");
                if (out->bytes_copied + est_bytes > policy.max_bytes_budget) {
                    ++out->deferred;
                    continue;
                }
            }
        }

        const int failed_before = out->failed;
        auto Copy = [&](const std::string& suffix) {
            CopyIfExists(src_dir + "/" + ep.stem + suffix,
                         dest_dir + "/" + ep.stem + suffix, &out->copied,
                         &out->failed, &out->bytes_copied);
        };
        if (!policy.metadata_only || bypass) {
            const std::string src_mcap = src_dir + "/" + ep.stem + ".mcap";
            if (!ep.expected_sha256.empty() &&
                autolink::common::PathExists(src_mcap) &&
                HexSha256File(src_mcap) != ep.expected_sha256) {
                ++out->failed;
                continue;  // Refuse to upload corrupted MCAP.
            }
            Copy(".mcap");
        }
        Copy(".sidecar.pb");
        Copy(".sidecar.json");
        Copy(".overlay.json");
        Copy(".observations.jsonl");
        // Commit manifest last so downstream watchers observe complete episodes.
        if (out->failed == failed_before) {
            Copy(".manifest.json");
        }
    }
    out->reason = out->failed == 0 ? "ok" : "copy_failed";
    return out->failed == 0;
}

}  // namespace recorder
}  // namespace robot
}  // namespace autoloop
