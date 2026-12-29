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
 * @file auto_labeler.cpp
 * @brief Rule-based episode auto-labeling and pool routing.
 */

#include "cloud/governance/auto_label/auto_labeler.hpp"

namespace autoloop {
namespace cloud {

common::Status AutoLabeler::Init() {
    ok_ = true;
    return common::Status::OK();
}

AutoLabelResult AutoLabeler::Label(const common::EpisodeSidecar& sidecar) const {
    AutoLabelResult res;
    res.episode_id = sidecar.episode_id();
    const bool version_ok = !sidecar.version().policy_version().empty() &&
                            !sidecar.version().env_version().empty() &&
                            !sidecar.version().git_sha().empty() &&
                            !sidecar.version().seed().empty();
    if (!sidecar.admitted() || !version_ok ||
        sidecar.content_sha256().empty()) {
        res.pool = "diagnostics";
        res.tags.emplace_back("not_admitted");
        res.needs_human_review = false;
        res.trainable = false;
        return res;
    }

    const int64_t duration_ns =
        sidecar.end().mono_ns() - sidecar.start().mono_ns();
    if (duration_ns <= 0) {
        res.tags.emplace_back("zero_duration");
    }

    // Priority convention: 0=P0 failure/safety, 1=P1 takeover, 2=P2 anomaly, 3=P3 success.
    if (sidecar.priority() == 0) {
        res.pool = "failure_pool";
        res.tags.emplace_back("p0_failure_or_safety");
        res.needs_human_review = true;
        res.trainable = false;
    } else if (sidecar.priority() == 1) {
        res.pool = "failure_pool";
        res.tags.emplace_back("p1_human_takeover");
        res.needs_human_review = true;
        res.trainable = false;
    } else if (sidecar.priority() == 2) {
        res.pool = "failure_pool";
        res.tags.emplace_back("p2_anomaly");
        res.needs_human_review = true;
        res.trainable = true;
    } else {
        res.pool = "success_pool";
        res.tags.emplace_back("p3_success");
        res.needs_human_review = false;
        res.trainable = true;
    }
    return res;
}

}  // namespace cloud
}  // namespace autoloop
