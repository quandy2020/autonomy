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
 * @file canary_rollout.hpp
 * @brief AD-style staged OTA rollout (Shadow -> Canary 5% -> 25% -> 50% -> Full) with auto-rollback.
 */

#include <cstdint>
#include <string>

#include "common/base/status.hpp"

namespace autoloop {
namespace cloud {

enum class RolloutStage {
    kShadow = 0,     ///< 0% actuation traffic; silent shadow comparison only.
    kCanary5 = 1,    ///< 5% canary fleet.
    kStaged25 = 2,   ///< 25% fleet.
    kStaged50 = 3,   ///< 50% fleet.
    kFull = 4,       ///< 100% fleet.
    kRolledBack = 5, ///< Circuit breaker tripped; rollback to baseline_version.
};

struct RolloutMetrics {
    uint64_t sample_episodes{0};
    double mps{0.0};                   ///< Failure rate.
    double mpd{0.0};                   ///< Safety-event rate (strictest breaker).
    double takeover_rate{0.0};         ///< Human takeover rate.
    double shadow_agreement{1.0};      ///< Shadow agreement rate (used in kShadow).
};

struct RolloutThresholds {
    uint64_t min_episodes_per_stage{20};
    double max_mps{0.05};
    double max_mpd{0.0};               ///< Zero-tolerance safety event rate by default.
    double max_takeover_rate{0.05};
    double min_shadow_agreement{0.95};
};

struct RolloutDecision {
    RolloutStage stage{RolloutStage::kShadow};
    int traffic_percent{0};
    std::string active_version;
    bool rollback_triggered{false};
    std::string reason;
};

struct CohortAssignment {
    std::string robot_id;
    int bucket{0};                  ///< Deterministic SHA-256 bucket in [0, 99].
    std::string active_version;     ///< Version actuating this robot.
    std::string shadow_version;     ///< Non-empty during kShadow for silent comparison.
    bool in_candidate_cohort{false};
};

class CanaryRolloutController {
public:
    common::Status Start(const std::string& candidate_version,
                         const std::string& baseline_version,
                         const RolloutThresholds& thresholds = {});

    /**
     * @brief Evaluate online fleet metrics: advance stage, hold, or trip circuit breaker.
     */
    RolloutDecision Evaluate(const RolloutMetrics& metrics);

    /**
     * @brief Deterministically route a robot_id to baseline or candidate cohort
     *        using SHA-256(candidate_version:robot_id) % 100 (monotonic across stages).
     */
    CohortAssignment AssignRobot(const std::string& robot_id) const;

    RolloutStage stage() const { return stage_; }
    int traffic_percent() const;
    const std::string& active_version() const;

private:
    RolloutStage stage_{RolloutStage::kShadow};
    std::string candidate_version_;
    std::string baseline_version_;
    RolloutThresholds thresholds_;
};

}  // namespace cloud
}  // namespace autoloop
