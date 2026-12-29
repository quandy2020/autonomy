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

#include "robot/model_sync/local_registry.hpp"

#include <filesystem>

#include "common/base/path_util.hpp"

namespace autoloop {
namespace robot {
namespace {

bool IsValidVersion(const std::string& version) {
    if (version.empty()) {
        return false;
    }
    if (version.find('/') != std::string::npos ||
        version.find('\\') != std::string::npos ||
        version.find("..") != std::string::npos) {
        return false;
    }
    return true;
}

bool AtomicWrite(const std::string& path, const std::string& content) {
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

}  // namespace

LocalRegistry::LocalRegistry(std::string root) : root_(std::move(root)) {}

common::Status LocalRegistry::SwitchTo(const std::string& version) {
    if (!IsValidVersion(version)) {
        return common::Status::Error("invalid version");
    }
    if (!common::EnsureDirectory(root_)) {
        return common::Status::Error("registry dir");
    }
    const std::string prev = Current();
    if (!prev.empty() && prev != version) {
        AtomicWrite(common::JoinPath(root_, "previous"), prev);
    }
    if (!AtomicWrite(common::JoinPath(root_, "current"), version)) {
        return common::Status::Error("write current");
    }
    return common::Status::OK();
}

common::Status LocalRegistry::Rollback() {
    const std::string prev = Previous();
    if (!IsValidVersion(prev)) {
        return common::Status::Error("no previous version");
    }
    return SwitchTo(prev);
}

std::string LocalRegistry::Current() const {
    std::string v;
    common::ReadFile(common::JoinPath(root_, "current"), &v);
    return v;
}

std::string LocalRegistry::Previous() const {
    std::string v;
    common::ReadFile(common::JoinPath(root_, "previous"), &v);
    return v;
}

}  // namespace robot
}  // namespace autoloop
