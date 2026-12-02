/*
 * Copyright 2026 Autodriver contributors duyongquan (quandy2020@126.com)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @file backend_plugin_loader.cpp
 * @brief On-demand dlopen loader for optional vendor backend plugin .so files.
 */

#include "autodriver/backend_plugin_loader.hpp"

#include <dlfcn.h>

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <filesystem>
#include <mutex>
#include <string>
#include <unordered_set>
#include <vector>

#include "autolink/common/log.hpp"

namespace autodriver {
namespace {

std::string NormalizeLower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return s;
}

std::string SelfLibraryDir() {
    Dl_info info{};
    if (dladdr(reinterpret_cast<const void*>(&EnsureBackendPluginLoaded),
               &info) != 0 &&
        info.dli_fname != nullptr) {
        std::error_code ec;
        const auto parent =
            std::filesystem::path(info.dli_fname).parent_path();
        if (!parent.empty() && std::filesystem::is_directory(parent, ec)) {
            return parent.string();
        }
    }
    return {};
}

std::vector<std::string> SplitColonPath(const char* raw) {
    std::vector<std::string> dirs;
    if (raw == nullptr || *raw == '\0') {
        return dirs;
    }
    std::string s(raw);
    std::size_t start = 0;
    while (start <= s.size()) {
        const std::size_t sep = s.find(':', start);
        const std::string item = (sep == std::string::npos)
                                     ? s.substr(start)
                                     : s.substr(start, sep - start);
        if (!item.empty()) {
            dirs.push_back(item);
        }
        if (sep == std::string::npos) {
            break;
        }
        start = sep + 1;
    }
    return dirs;
}

}  // namespace

std::string BackendPluginLibraryName(const std::string& backend) {
    const std::string key = NormalizeLower(backend);
    if (key == "realsense") {
        return "libautodriver_realsense.so";
    }
    if (key == "orbbec") {
        return "libautodriver_orbbec.so";
    }
    if (key == "hesai" || key == "pandar") {
        return "libautodriver_hesai.so";
    }
    if (key == "livox") {
        return "libautodriver_livox.so";
    }
    if (key == "rplidar" || key == "slamtec") {
        return "libautodriver_rplidar.so";
    }
    return {};
}

bool EnsureBackendPluginLoaded(const std::string& backend,
                               const std::string& plugin_dir) {
    const std::string lib_name = BackendPluginLibraryName(backend);
    if (lib_name.empty()) {
        return true;
    }

    static std::mutex mu;
    static std::unordered_set<std::string> loaded;
    std::lock_guard<std::mutex> lock(mu);
    if (loaded.count(lib_name) != 0) {
        return true;
    }

    std::vector<std::string> candidates;
    if (!plugin_dir.empty()) {
        candidates.push_back(
            (std::filesystem::path(plugin_dir) / lib_name).string());
    }
    const std::string self_dir = SelfLibraryDir();
    if (!self_dir.empty()) {
        candidates.push_back(
            (std::filesystem::path(self_dir) / lib_name).string());
    }
    for (const auto& dir : SplitColonPath(std::getenv("AUTOLINK_LIB_PATH"))) {
        candidates.push_back((std::filesystem::path(dir) / lib_name).string());
    }
    candidates.push_back(lib_name);

    std::string last_error;
    for (const auto& candidate : candidates) {
        if (candidate != lib_name) {
            std::error_code ec;
            if (!std::filesystem::exists(candidate, ec)) {
                continue;
            }
        }
        void* handle = dlopen(candidate.c_str(), RTLD_NOW | RTLD_GLOBAL);
        if (handle != nullptr) {
            loaded.insert(lib_name);
            AINFO << "loaded backend plugin: " << candidate;
            return true;
        }
        if (const char* err = dlerror()) {
            last_error = err;
        }
    }

    AWARN << "failed to load backend plugin " << lib_name << " for backend '"
          << backend << "'"
          << (last_error.empty() ? "" : (": " + last_error));
    return false;
}

}  // namespace autodriver
