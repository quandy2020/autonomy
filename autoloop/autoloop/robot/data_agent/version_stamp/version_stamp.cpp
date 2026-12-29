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
 * @file version_stamp.cpp
 * @brief Env-backed quadruple (AUTOLOOP_* then AUTONOMY_*).
 */

#include "robot/data_agent/version_stamp/version_stamp.hpp"

#include <algorithm>
#include <cctype>

#include "common/base/path_util.hpp"

namespace autoloop {
namespace robot {
namespace {

std::string Trim(const std::string& s) {
    size_t start = 0;
    while (start < s.size() &&
           std::isspace(static_cast<unsigned char>(s[start]))) {
        ++start;
    }
    size_t end = s.size();
    while (end > start &&
           std::isspace(static_cast<unsigned char>(s[end - 1]))) {
        --end;
    }
    return s.substr(start, end - start);
}

std::string ToLower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return s;
}

bool Missing(const std::string& value) {
    const std::string t = ToLower(Trim(value));
    return t.empty() || t == "unknown" || t == "none" || t == "null" ||
           t == "unset";
}

}  // namespace

bool IsAdmitted(const common::VersionTuple& tuple) {
    return !Missing(tuple.policy_version()) && !Missing(tuple.env_version()) &&
           !Missing(tuple.git_sha()) && !Missing(tuple.seed());
}

VersionCheck MakeVersionTuple() {
    VersionCheck c;
    auto field = [](const char* a, const char* b, const char* fb) {
        std::string v = Trim(common::GetEnv(a));
        if (v.empty()) {
            v = Trim(common::GetEnv(b, fb));
        }
        return v;
    };
    std::string policy = Trim(common::GetEnv("AUTOLOOP_POLICY_VERSION"));
    if (policy.empty()) {
        policy = field("AUTONOMY_POLICY_VERSION", "AUTONOMY_SOFTWARE_VERSION", "");
    }
    c.tuple.set_policy_version(policy);
    c.tuple.set_env_version(field("AUTOLOOP_ENV_VERSION", "AUTONOMY_ENV_VERSION", ""));
#ifdef AUTOLOOP_GIT_SHA
    const char* compiled = AUTOLOOP_GIT_SHA;
#else
    const char* compiled = "";
#endif
    std::string sha = field("AUTOLOOP_GIT_SHA", "AUTONOMY_GIT_SHA", compiled);
    c.tuple.set_git_sha(sha);
    c.tuple.set_seed(field("AUTOLOOP_SEED", "AUTONOMY_SEED", ""));
    if (Missing(c.tuple.policy_version())) {
        c.missing.emplace_back("policy_version");
    }
    if (Missing(c.tuple.env_version())) {
        c.missing.emplace_back("env_version");
    }
    if (Missing(c.tuple.git_sha())) {
        c.missing.emplace_back("git_sha");
    }
    if (Missing(c.tuple.seed())) {
        c.missing.emplace_back("seed");
    }
    c.admitted = c.missing.empty();
    return c;
}

}  // namespace robot
}  // namespace autoloop
