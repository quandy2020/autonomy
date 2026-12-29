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

#include "cloud/ingestion/record_receiver/archive_store.hpp"

#include <filesystem>

#include "common/base/path_util.hpp"

namespace autoloop {
namespace cloud {
namespace {

bool IsSafeEpisodeId(const std::string& id) {
    return !id.empty() && id.find('/') == std::string::npos &&
           id.find('\\') == std::string::npos &&
           id.find("..") == std::string::npos;
}

}  // namespace

ArchiveStore::ArchiveStore(std::string root) : root_(std::move(root)) {}

common::Status ArchiveStore::Put(const std::string& src_dir,
                                 const common::EpisodeSidecar& sc) {
    if (!IsSafeEpisodeId(sc.episode_id())) {
        return common::Status::Error("invalid episode_id");
    }
    if (!common::EnsureDirectory(root_)) {
        return common::Status::Error("mkdir root");
    }
    const auto dst = common::JoinPath(root_, sc.episode_id());
    const auto tmp_dir = dst + ".tmp";
    std::error_code ec;
    std::filesystem::remove_all(tmp_dir, ec);
    if (!common::EnsureDirectory(tmp_dir)) {
        return common::Status::Error("mkdir");
    }
    for (const auto& f : common::ListFiles(src_dir)) {
        if (!common::CopyFile(common::JoinPath(src_dir, f),
                              common::JoinPath(tmp_dir, f))) {
            std::filesystem::remove_all(tmp_dir, ec);
            return common::Status::Error(f);
        }
    }
    std::filesystem::remove_all(dst, ec);
    std::filesystem::rename(tmp_dir, dst, ec);
    if (ec) {
        std::filesystem::remove_all(tmp_dir, ec);
        return common::Status::Error("rename");
    }
    return common::Status::OK();
}

}  // namespace cloud
}  // namespace autoloop
