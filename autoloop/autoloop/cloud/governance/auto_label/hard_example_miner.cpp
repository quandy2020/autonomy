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
 * @file hard_example_miner.cpp
 * @brief AD-style active learning scorer and failure-to-regression promoter.
 */

#include "cloud/governance/auto_label/hard_example_miner.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_map>
#include <unordered_set>

namespace autoloop {
namespace cloud {

std::vector<ScoredExample> HardExampleMiner::MineTopK(
    const std::vector<MiningCandidate>& candidates, size_t k) const {
    if (candidates.empty() || k == 0) {
        return {};
    }
    std::unordered_map<std::string, size_t> scene_freq;
    for (const auto& c : candidates) {
        ++scene_freq[c.scene_tag.empty() ? "default" : c.scene_tag];
    }

    std::vector<ScoredExample> scored;
    scored.reserve(candidates.size());
    for (const auto& c : candidates) {
        if (c.episode_id.empty()) {
            continue;
        }
        double severity = 0.2;
        if (c.priority == 0) {
            severity = 4.0;
        } else if (c.priority == 1) {
            severity = 3.0;
        } else if (c.priority == 2) {
            severity = 1.5;
        }
        const double div =
            std::isfinite(c.shadow_divergence) && c.shadow_divergence > 0.0
                ? std::min(c.shadow_divergence, 3.0)
                : 0.0;
        const double unc =
            std::isfinite(c.model_uncertainty)
                ? std::clamp(c.model_uncertainty, 0.0, 1.0)
                : 0.0;
        const std::string tag = c.scene_tag.empty() ? "default" : c.scene_tag;
        const double rarity =
            1.0 / std::sqrt(static_cast<double>(scene_freq[tag]));

        ScoredExample ex;
        ex.episode_id = c.episode_id;
        ex.scene_tag = tag;
        ex.score = severity + 1.5 * div + 1.0 * unc + 1.0 * rarity;
        ex.promote_to_regression =
            (c.priority == 0 && c.human_confirmed_failure && !c.seed.empty());
        scored.push_back(std::move(ex));
    }
    std::stable_sort(scored.begin(), scored.end(),
                     [](const ScoredExample& a, const ScoredExample& b) {
                         return a.score > b.score;
                     });
    if (scored.size() > k) {
        scored.resize(k);
    }
    return scored;
}

std::vector<PromotedRegressionCase> HardExampleMiner::PromoteToRegression(
    const std::vector<MiningCandidate>& candidates) const {
    std::vector<PromotedRegressionCase> out;
    std::unordered_set<std::string> seen;
    for (const auto& c : candidates) {
        if (c.episode_id.empty() || c.seed.empty()) {
            continue;
        }
        if (c.priority != 0 || !c.human_confirmed_failure) {
            continue;
        }
        if (!seen.insert(c.episode_id).second) {
            continue;
        }
        PromotedRegressionCase rc;
        rc.scene_id = "reg_" + c.episode_id;
        rc.episode_id = c.episode_id;
        rc.seed = c.seed;
        out.push_back(std::move(rc));
    }
    return out;
}

}  // namespace cloud
}  // namespace autoloop
