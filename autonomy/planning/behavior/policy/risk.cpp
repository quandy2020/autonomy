/*
 * Copyright 2025 The Openbot Authors (duyongquan)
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
 * @file risk.cpp
 * @brief Select compatible suffixes and score their probability-weighted tail loss (implementation).
 */
#include "autonomy/planning/behavior/policy/risk.hpp"
#include "autonomy/planning/behavior/policy/cvar.hpp"
#include "autonomy/planning/behavior/model/scene.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace autonomy::planning::behavior::detail {
// Select the best feasible suffix per scene, subject to identical
// controls through the shared prefix. CVaR is monotone in each scene's total
// loss.
std::vector<const Script*> PolicySelector::Select(
    const std::vector<Script>& scripts, int shared, std::size_t count) {
    std::vector<const Script*> best(count, nullptr);
    for (const Script& script : scripts) {
        if (script.change < shared)
            continue;
        for (std::size_t j = 0; j < count; ++j) {
            if (script.costs[j] <
                (best[j] ? best[j]->costs[j] : Rollout::kBlocked))
                best[j] = &script;
        }
    }
    if (std::find(best.begin(), best.end(), nullptr) != best.end())
        return {};
    return best;
}

// Locate the last shared sample before scene divergence.
int PolicySelector::BranchTime(const std::vector<const Script*>& best,
                               const Options& o) {
    if (std::all_of(best.begin(), best.end(),
                    [&](const Script* s) { return s == best.front(); }))
        return o.steps();
    for (int i = 2; i <= o.max_shared_steps(); ++i) {
        for (std::size_t j = 0; j < best.size(); ++j) {
            for (std::size_t k = 0; k < j; ++k) {
                const State& a = best[j]->path[i];
                const State& b = best[k]->path[i];
                if (Scene::Distance(a.position, b.position) +
                        o.dt() * std::abs(a.speed - b.speed) >=
                    o.divergence())
                    return i - 1;
            }
        }
    }
    return o.max_shared_steps();
}

void PolicySelector::Evaluate(Action first, const Options& o,
                              const std::vector<Scenario>& scenes,
                              const std::vector<Script>& scripts,
                              std::size_t stop, Decision& result) {
    auto best = Select(scripts, 1, scenes.size());
    if (best.empty())
        return;
    int shared = BranchTime(best, o);
    if (shared < o.steps()) {
        // A delayed switch may lose feasibility. Move the split earlier.
        while (shared > 1) {
            auto constrained = Select(scripts, shared, scenes.size());
            if (!constrained.empty()) {
                best = std::move(constrained);
                break;
            }
            --shared;
        }
    }
    result = Decision{};
    result.status = Status::kSuccess;
    result.action = first;
    result.shared_steps = shared;
    result.fallback = scripts[stop].path;
    result.branches.reserve(scenes.size());
    for (std::size_t j = 0; j < scenes.size(); ++j) {
        const Script& s = *best[j];
        Branch branch;
        branch.scenario_index = static_cast<std::uint32_t>(j);
        branch.probability = scenes[j].weight;
        branch.cost = s.costs[j];
        branch.next = s.next;
        branch.switch_step = s.change;
        branch.trajectory = s.path;
        result.branches.push_back(std::move(branch));
    }
    result.cost = Cvar::TailCost(result, o.alpha());
}
}  // namespace autonomy::planning::behavior::detail
