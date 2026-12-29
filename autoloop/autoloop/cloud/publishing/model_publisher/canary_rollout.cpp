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
 * @file canary_rollout.cpp
 * @brief AD-style staged OTA rollout (Shadow -> Canary 5% -> 25% -> 50% -> Full) with auto-rollback.
 */

#include "cloud/publishing/model_publisher/canary_rollout.hpp"

#include <cmath>

namespace autoloop {
namespace cloud {

common::Status CanaryRolloutController::Start(
    const std::string& candidate_version, const std::string& baseline_version,
    const RolloutThresholds& thresholds) {
    if (candidate_version.empty() || baseline_version.empty()) {
        return common::Status::Error("empty version");
    }
    candidate_version_ = candidate_version;
    baseline_version_ = baseline_version;
    thresholds_ = thresholds;
    stage_ = RolloutStage::kShadow;
    return common::Status::OK();
}

int CanaryRolloutController::traffic_percent() const {
    switch (stage_) {
        case RolloutStage::kShadow:
            return 0;
        case RolloutStage::kCanary5:
            return 5;
        case RolloutStage::kStaged25:
            return 25;
        case RolloutStage::kStaged50:
            return 50;
        case RolloutStage::kFull:
            return 100;
        case RolloutStage::kRolledBack:
            return 0;
    }
    return 0;
}

const std::string& CanaryRolloutController::active_version() const {
    if (stage_ == RolloutStage::kRolledBack || stage_ == RolloutStage::kShadow) {
        return baseline_version_;
    }
    return candidate_version_;
}

RolloutDecision CanaryRolloutController::Evaluate(const RolloutMetrics& m) {
    RolloutDecision d;
    if (stage_ == RolloutStage::kRolledBack) {
        d.stage = stage_;
        d.traffic_percent = 0;
        d.active_version = baseline_version_;
        d.rollback_triggered = true;
        d.reason = "already_rolled_back";
        return d;
    }
    if (!std::isfinite(m.mps) || !std::isfinite(m.mpd) ||
        !std::isfinite(m.takeover_rate) || !std::isfinite(m.shadow_agreement)) {
        stage_ = RolloutStage::kRolledBack;
        d.stage = stage_;
        d.traffic_percent = 0;
        d.active_version = baseline_version_;
        d.rollback_triggered = true;
        d.reason = "non_finite_metrics";
        return d;
    }

    // Circuit breaker: safety (MPD), MPS, or takeover breach immediately rolls back.
    std::string breach;
    if (m.mpd > thresholds_.max_mpd) {
        breach += "mpd_exceeded;";
    }
    if (m.mps > thresholds_.max_mps) {
        breach += "mps_exceeded;";
    }
    if (m.takeover_rate > thresholds_.max_takeover_rate) {
        breach += "takeover_exceeded;";
    }
    if (stage_ == RolloutStage::kShadow &&
        m.sample_episodes >= thresholds_.min_episodes_per_stage &&
        m.shadow_agreement < thresholds_.min_shadow_agreement) {
        breach += "shadow_agreement_low;";
    }

    if (!breach.empty()) {
        stage_ = RolloutStage::kRolledBack;
        d.stage = stage_;
        d.traffic_percent = 0;
        d.active_version = baseline_version_;
        d.rollback_triggered = true;
        d.reason = breach;
        return d;
    }

    // Hold current stage until minimum statistical volume is observed.
    if (m.sample_episodes < thresholds_.min_episodes_per_stage) {
        d.stage = stage_;
        d.traffic_percent = traffic_percent();
        d.active_version = active_version();
        d.reason = "holding_for_min_episodes";
        return d;
    }

    // Advance one stage if not yet at Full.
    if (stage_ == RolloutStage::kShadow) {
        stage_ = RolloutStage::kCanary5;
    } else if (stage_ == RolloutStage::kCanary5) {
        stage_ = RolloutStage::kStaged25;
    } else if (stage_ == RolloutStage::kStaged25) {
        stage_ = RolloutStage::kStaged50;
    } else if (stage_ == RolloutStage::kStaged50) {
        stage_ = RolloutStage::kFull;
    }

    d.stage = stage_;
    d.traffic_percent = traffic_percent();
    d.active_version = active_version();
    d.reason = stage_ == RolloutStage::kFull ? "full_rollout" : "advanced";
    return d;
}

}  // namespace cloud
}  // namespace autoloop
