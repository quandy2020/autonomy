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

#pragma once

/**
 * @file conf_loader.hpp
 * @brief Autolink-style configuration resolver and protobuf parameter loader.
 *
 * Resolution order (matching autolink::common::GetFilePathWithEnv conventions):
 *   1. Absolute path or existing relative path from current working directory
 *   2. AUTOLOOP_CONF_PATH (colon-separated dirs; searches <dir>/<file> and <dir>/conf/<file>)
 *   3. AUTOLINK_CONF_PATH (colon-separated dirs; standard autolink search env)
 *   4. AUTONOMY_CONF_PATH (colon-separated dirs; workspace integration fallback)
 *   5. AUTOLOOP_PATH/conf/<file> and ~/.autoloop/conf/<file>
 *   6. Compiled source-tree default conf/ directory (AUTOLOOP_DEFAULT_CONF_DIR)
 */

#include <cstdlib>
#include <filesystem>
#include <string>
#include <vector>

#include "autolink/common/file.hpp"
#include "google/protobuf/message.h"

namespace autoloop {
namespace common {

inline bool ResolveAutoloopConfPath(const std::string& conf_file,
                                    std::string* resolved) {
    if (conf_file.empty() || resolved == nullptr) {
        return false;
    }

    // 1. Direct absolute or CWD-relative path.
    if (autolink::common::PathIsAbsolute(conf_file)) {
        if (autolink::common::PathExists(conf_file)) {
            *resolved = conf_file;
            return true;
        }
        return false;
    }
    if (autolink::common::PathExists(conf_file)) {
        *resolved = conf_file;
        return true;
    }

    // 2-4. Standard autolink / autoloop / autonomy env search paths.
    static constexpr const char* kEnvVars[] = {
        "AUTOLOOP_CONF_PATH",
        "AUTOLINK_CONF_PATH",
        "AUTONOMY_CONF_PATH",
    };
    const std::string under_conf = "conf/" + conf_file;
    for (const char* env_var : kEnvVars) {
        if (autolink::common::GetFilePathWithEnv(conf_file, env_var,
                                                 resolved) ||
            autolink::common::GetFilePathWithEnv(under_conf, env_var,
                                                 resolved)) {
            return true;
        }
    }

    // 5. AUTOLOOP_PATH and user home defaults.
    if (const char* root = std::getenv("AUTOLOOP_PATH");
        root != nullptr && root[0] != '\0') {
        const auto p = std::filesystem::path(root) / "conf" / conf_file;
        if (std::filesystem::is_regular_file(p)) {
            *resolved = p.string();
            return true;
        }
    }
    if (const char* home = std::getenv("HOME");
        home != nullptr && home[0] != '\0') {
        const auto p =
            std::filesystem::path(home) / ".autoloop" / "conf" / conf_file;
        if (std::filesystem::is_regular_file(p)) {
            *resolved = p.string();
            return true;
        }
    }

    // 6. Local conf/ relative to CWD and compiled source-tree default.
    if (autolink::common::PathExists(under_conf)) {
        *resolved = under_conf;
        return true;
    }
#ifdef AUTOLOOP_DEFAULT_CONF_DIR
    {
        const auto p =
            std::filesystem::path(AUTOLOOP_DEFAULT_CONF_DIR) / conf_file;
        if (std::filesystem::is_regular_file(p)) {
            *resolved = p.string();
            return true;
        }
    }
#endif
    return false;
}

/**
 * @brief Load a protobuf text (.pb.txt / .pb.conf) or binary (.bin) config via autolink.
 * @param [in] conf_file: Config file name or path (e.g. "recorder.pb.txt").
 * @param [out] config: Target protobuf message.
 * @param [out] resolved_path: Optional output receiving the resolved filesystem path.
 * @return True if resolved and parsed cleanly.
 */
template <typename ProtoT>
bool LoadAutoloopConf(const std::string& conf_file, ProtoT* config,
                      std::string* resolved_path = nullptr) {
    if (config == nullptr) {
        return false;
    }
    std::string path;
    if (!ResolveAutoloopConfPath(conf_file, &path)) {
        return false;
    }
    if (!autolink::common::GetProtoFromFile(path, config)) {
        return false;
    }
    if (resolved_path != nullptr) {
        *resolved_path = path;
    }
    return true;
}

}  // namespace common
}  // namespace autoloop
