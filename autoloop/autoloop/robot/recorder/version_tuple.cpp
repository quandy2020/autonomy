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
 * @file version_tuple.cpp
 * @brief Assemble and admit the policy/env/git/seed version quadruple.
 */

#include "robot/recorder/version_tuple.hpp"

#include <algorithm>
#include <cctype>

#include "autolink/common/environment.hpp"

namespace autoloop {
namespace robot {
namespace recorder {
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

std::string EnvOr(const char* key, const std::string& fallback) {
    const std::string env = Trim(autolink::common::GetEnv(key));
    return env.empty() ? Trim(fallback) : env;
}

std::string ParseGitSha(const std::string& configured) {
    const std::string trimmed = Trim(configured);
    if (!trimmed.empty()) {
        return trimmed;
    }
    const std::string from_env = EnvOr("AUTOLOOP_GIT_SHA", EnvOr("AUTONOMY_GIT_SHA", ""));
    if (!from_env.empty()) {
        return from_env;
    }
#ifdef AUTOLOOP_GIT_SHA
    const char* compiled = AUTOLOOP_GIT_SHA;
    if (compiled != nullptr && compiled[0] != '\0') {
        const std::string c = Trim(compiled);
        if (!c.empty() && ToLower(c) != "unknown") {
            return c;
        }
    }
#endif
    return {};
}

bool Missing(const std::string& value) {
    const std::string t = ToLower(Trim(value));
    return t.empty() || t == "unknown" || t == "none" || t == "null" ||
           t == "unset";
}

}  // namespace

bool IsAdmitted(const proto::VersionTuple& tuple) {
    return !Missing(tuple.policy_version()) && !Missing(tuple.env_version()) &&
           !Missing(tuple.git_sha()) && !Missing(tuple.seed());
}

VersionCheck MakeVersionTuple(const proto::RecorderOptions& options) {
    VersionCheck check;
    auto* tuple = &check.tuple;
    tuple->set_policy_version(EnvOr(
        "AUTOLOOP_POLICY_VERSION",
        EnvOr("AUTONOMY_POLICY_VERSION",
              EnvOr("AUTONOMY_SOFTWARE_VERSION", options.policy_version()))));
    tuple->set_env_version(EnvOr(
        "AUTOLOOP_ENV_VERSION",
        EnvOr("AUTONOMY_ENV_VERSION", options.env_version())));
    tuple->set_seed(
        EnvOr("AUTOLOOP_SEED", EnvOr("AUTONOMY_SEED", options.seed())));
    tuple->set_git_sha(ParseGitSha(options.git_sha()));

    if (Missing(tuple->policy_version())) {
        check.missing.emplace_back("policy_version");
    }
    if (Missing(tuple->env_version())) {
        check.missing.emplace_back("env_version");
    }
    if (Missing(tuple->git_sha())) {
        check.missing.emplace_back("git_sha");
    }
    if (Missing(tuple->seed())) {
        check.missing.emplace_back("seed");
    }
    check.admitted = check.missing.empty();
    return check;
}

}  // namespace recorder
}  // namespace robot
}  // namespace autoloop
