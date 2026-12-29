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
 * @file hard_example_miner.hpp
 * @brief AD-style active learning scorer and failure-to-regression promoter.
 */

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace autoloop {
namespace cloud {

struct MiningCandidate {
    std::string episode_id;
    std::string scene_tag;
    std::string seed;
    int32_t priority{3};             ///< 0=P0, 1=P1, 2=P2, 3=P3.
    double shadow_divergence{0.0};   ///< Max or mean shadow divergence in [0, +inf).
    double model_uncertainty{0.0};   ///< Policy entropy/uncertainty in [0, 1].
    bool human_confirmed_failure{false};
};

struct ScoredExample {
    std::string episode_id;
    std::string scene_tag;
    double score{0.0};
    bool promote_to_regression{false};
};

struct PromotedRegressionCase {
    std::string scene_id;
    std::string episode_id;
    std::string seed;
};

/**
 * @brief Scores corner cases using severity, shadow divergence, uncertainty, and scene rarity.
 */
class HardExampleMiner {
public:
    /**
     * @brief Rank candidates descending by active-learning value score; returns top K.
     */
    std::vector<ScoredExample> MineTopK(
        const std::vector<MiningCandidate>& candidates, size_t k) const;

    /**
     * @brief Promote confirmed P0 failures with valid seeds into permanent regression scenes.
     */
    std::vector<PromotedRegressionCase> PromoteToRegression(
        const std::vector<MiningCandidate>& candidates) const;
};

}  // namespace cloud
}  // namespace autoloop
