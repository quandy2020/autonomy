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
 * @file object_store.cpp
 * @brief Atomic POSIX IObjectStore backend with path traversal protection and SHA-256 verification.
 */

#include "cloud/ingestion/record_receiver/object_store.hpp"

#include <algorithm>
#include <filesystem>

#include "common/base/hash_util.hpp"
#include "common/base/path_util.hpp"

namespace autoloop {
namespace cloud {

LocalPosixObjectStore::LocalPosixObjectStore(std::string root_dir)
    : root_dir_(std::move(root_dir)) {}

bool LocalPosixObjectStore::ResolveSafe(const std::string& key,
                                        std::string* full_path) const {
    if (root_dir_.empty() || key.empty() || key.front() == '/' ||
        key.find('\\') != std::string::npos ||
        key.find("..") != std::string::npos) {
        return false;
    }
    *full_path = common::JoinPath(root_dir_, key);
    return true;
}

common::Status LocalPosixObjectStore::PutFile(
    const std::string& key, const std::string& local_src_path,
    const std::string& expected_sha256) {
    std::string dst;
    if (!ResolveSafe(key, &dst)) {
        return common::Status::Error("unsafe object key");
    }
    if (!expected_sha256.empty()) {
        std::string actual;
        if (!common::Sha256File(local_src_path, &actual) ||
            !common::ConstantTimeEquals(actual, expected_sha256)) {
            return common::Status::Error("object sha256 mismatch");
        }
    }
    const std::string parent = common::DirName(dst);
    if (!common::EnsureDirectory(parent)) {
        return common::Status::Error("mkdir object parent failed");
    }
    const std::string tmp = dst + ".tmp";
    if (!common::CopyFile(local_src_path, tmp)) {
        std::error_code ec;
        std::filesystem::remove(tmp, ec);
        return common::Status::Error("copy object failed");
    }
    std::error_code ec;
    std::filesystem::rename(tmp, dst, ec);
    if (ec) {
        std::filesystem::remove(tmp, ec);
        return common::Status::Error("rename object failed");
    }
    return common::Status::OK();
}

common::Status LocalPosixObjectStore::GetFile(
    const std::string& key, const std::string& local_dst_path) const {
    std::string src;
    if (!ResolveSafe(key, &src) || !common::PathExists(src)) {
        return common::Status::Error("object not found");
    }
    if (!common::EnsureDirectory(common::DirName(local_dst_path))) {
        return common::Status::Error("mkdir dst failed");
    }
    const std::string tmp = local_dst_path + ".tmp";
    if (!common::CopyFile(src, tmp)) {
        std::error_code ec;
        std::filesystem::remove(tmp, ec);
        return common::Status::Error("copy object failed");
    }
    std::error_code ec;
    std::filesystem::rename(tmp, local_dst_path, ec);
    if (ec) {
        std::filesystem::remove(tmp, ec);
        return common::Status::Error("rename dst failed");
    }
    return common::Status::OK();
}

bool LocalPosixObjectStore::Exists(const std::string& key) const {
    std::string full;
    return ResolveSafe(key, &full) && common::PathExists(full);
}

common::Status LocalPosixObjectStore::Delete(const std::string& key) {
    std::string full;
    if (!ResolveSafe(key, &full)) {
        return common::Status::Error("unsafe object key");
    }
    std::error_code ec;
    std::filesystem::remove(full, ec);
    return ec ? common::Status::Error("delete object failed")
              : common::Status::OK();
}

std::vector<std::string> LocalPosixObjectStore::List(
    const std::string& prefix) const {
    std::vector<std::string> out;
    if (root_dir_.empty() || !std::filesystem::exists(root_dir_)) {
        return out;
    }
    const std::filesystem::path root(root_dir_);
    for (const auto& entry :
         std::filesystem::recursive_directory_iterator(root)) {
        if (!entry.is_regular_file()) continue;
        std::error_code ec;
        const auto rel =
            std::filesystem::relative(entry.path(), root, ec).generic_string();
        if (!ec && rel.rfind(prefix, 0) == 0) {
            out.push_back(rel);
        }
    }
    std::sort(out.begin(), out.end());
    return out;
}

}  // namespace cloud
}  // namespace autoloop
