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
 * @file disk_guard.cpp
 * @brief First-principles disk space circuit breaker & P3/P2 FIFO eviction.
 */

#include "robot/recorder/disk_guard.hpp"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <vector>

#include "nlohmann/json.hpp"

namespace autoloop {
namespace robot {
namespace recorder {
namespace {

namespace fs = std::filesystem;

uint64_t AvailableBytes(const std::string& dir) {
    std::error_code ec;
    const auto info = fs::space(dir, ec);
    if (ec) {
        return 0;
    }
    return static_cast<uint64_t>(info.available);
}

struct EvictCandidate {
    std::string stem;
    int priority_rank{3};  ///< 3=P3 (evict first), 2=P2, 1=P1. P0 never evicted.
    fs::file_time_type mtime;
};

int ParsePriorityRank(const std::string& p) {
    if (p == "PRIORITY_P0" || p == "P0") return 0;
    if (p == "PRIORITY_P1" || p == "P1") return 1;
    if (p == "PRIORITY_P2" || p == "P2") return 2;
    return 3;
}

}  // namespace

DiskGuardResult EnsureDiskHeadroom(const std::string& dir,
                                   uint64_t min_free_bytes) {
    DiskGuardResult res;
    if (dir.empty()) {
        return res;
    }
    std::error_code ec;
    fs::create_directories(dir, ec);
    res.available_bytes = AvailableBytes(dir);
    if (min_free_bytes == 0 || res.available_bytes >= min_free_bytes) {
        res.write_allowed = true;
        return res;
    }

    constexpr char kSuffix[] = ".manifest.json";
    std::vector<EvictCandidate> cands;
    for (const auto& entry : fs::directory_iterator(dir, ec)) {
        if (!entry.is_regular_file()) {
            continue;
        }
        const std::string name = entry.path().filename().string();
        if (name.size() < sizeof(kSuffix) - 1 ||
            name.compare(name.size() - (sizeof(kSuffix) - 1),
                         sizeof(kSuffix) - 1, kSuffix) != 0) {
            continue;
        }
        std::ifstream in(entry.path());
        auto j = nlohmann::json::parse(in, nullptr, false);
        const int rank = j.is_discarded()
                             ? 3
                             : ParsePriorityRank(j.value("priority", "PRIORITY_P3"));
        if (rank == 0) {
            continue;  // Never auto-evict P0 safety/failure evidence.
        }
        std::string stem =
            j.is_discarded() ? "" : j.value("episode_id", std::string{});
        if (stem.empty()) {
            stem = name.substr(0, name.size() - (sizeof(kSuffix) - 1));
        }
        if (stem.find('/') != std::string::npos ||
            stem.find("..") != std::string::npos) {
            continue;
        }
        cands.push_back({stem, rank, entry.last_write_time(ec)});
    }

    // Evict lowest-value (P3 -> P2 -> P1) and oldest episodes first.
    std::sort(cands.begin(), cands.end(),
              [](const EvictCandidate& a, const EvictCandidate& b) {
                  if (a.priority_rank != b.priority_rank) {
                      return a.priority_rank > b.priority_rank;
                  }
                  return a.mtime < b.mtime;
              });

    static const char* kExts[] = {".mcap",         ".sidecar.pb",
                                  ".sidecar.json", ".overlay.json",
                                  ".observations.jsonl", ".manifest.json"};
    for (const auto& c : cands) {
        if (res.available_bytes >= min_free_bytes) {
            break;
        }
        for (const char* ext : kExts) {
            fs::remove(fs::path(dir) / (c.stem + ext), ec);
        }
        ++res.evicted_episodes;
        res.available_bytes = AvailableBytes(dir);
    }

    res.write_allowed = (res.available_bytes >= min_free_bytes);
    return res;
}

}  // namespace recorder
}  // namespace robot
}  // namespace autoloop
