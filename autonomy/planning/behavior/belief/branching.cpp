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
 * @file branching.cpp
 * @brief Guided expansion of agent modes in order of first conflict (implementation).
 */
#include "autonomy/planning/behavior/belief/branching.hpp"
#include <algorithm>
#include <cmath>
#include <numeric>
#include "autonomy/planning/behavior/policy/rollout.hpp"
#include "autonomy/planning/behavior/model/scene.hpp"

namespace autonomy::planning::behavior::detail {
GuidedBranching::GuidedBranching(const Request& request, const Options& options)
    : request_(request), options_(options) {}

bool GuidedBranching::Validate() const {
    if (!request_.predictions.empty() && !request_.scenarios.empty())
        return false;
    if (options_.max_scenarios() < 1 || options_.max_scenarios() > 256)
        return false;
    for (const auto& agent : request_.predictions) {
        if (agent.modes.empty() || agent.weights.size() != agent.modes.size())
            return false;
        double sum = 0;
        for (std::size_t i = 0; i < agent.modes.size(); ++i) {
            if (!Scene::ValidAgent(agent.modes[i]) || !(agent.weights[i] > 0))
                return false;
            sum += agent.weights[i];
        }
        if (!std::isfinite(sum))
            return false;
    }
    return true;
}

void GuidedBranching::Build(Action root, std::vector<Scenario>& scenes) {
    const int n = static_cast<int>(request_.predictions.size());
    std::vector<int> conflict(n, options_.steps()), order(n);
    std::iota(order.begin(), order.end(), 0);
    State a = request_.robot, b;
    for (int i = 0; i < options_.steps(); ++i) {
        Rollout::Advance(a, b, root, request_.local_goal, options_);
        for (int j = 0; j < n; ++j) {
            if (conflict[j] != options_.steps())
                continue;
            for (const auto& mode : request_.predictions[j].modes) {
                if (Scene::Clearance(a.position, b.position, mode, i,
                                     options_) <= Scene::kProximity) {
                    conflict[j] = i;
                    break;
                }
            }
        }
        std::swap(a, b);
    }
    std::stable_sort(order.begin(), order.end(),
                     [&](int i, int j) { return conflict[i] < conflict[j]; });
    scenes.assign(1, Scenario{});
    indices_.assign(1, std::vector<int>(n, -1));
    for (int j : order) {
        const auto& agent = request_.predictions[j];
        const int mode_count = static_cast<int>(agent.modes.size());
        const int count = static_cast<int>(scenes.size());
        if (mode_count > 1 &&
            (conflict[j] == options_.steps() ||
             mode_count > options_.max_scenarios() / count)) {
            // Every reachable mode is still checked at every time step,
            // including after a turn. Unreachable modes are culled after
            // validation to avoid redundant swept-disc tests.
            for (const auto& mode : agent.modes) {
                if (!Scene::Reachable(request_.robot.position, mode, options_))
                    continue;
                for (auto& scene : scenes)
                    scene.obstacles.push_back(mode);
            }
            continue;
        }
        const double sum =
            std::accumulate(agent.weights.begin(), agent.weights.end(), 0.0);
        scenes.resize(count * mode_count);
        indices_.resize(scenes.size());
        for (int m = mode_count - 1; m >= 0; --m) {
            const bool reachable = Scene::Reachable(request_.robot.position,
                                                    agent.modes[m], options_);
            for (int i = 0; i < count; ++i) {
                const int k = m * count + i;
                if (k != i) {
                    scenes[k] = scenes[i];
                    indices_[k] = indices_[i];
                }
                scenes[k].weight *= agent.weights[m] / sum;
                if (reachable)
                    scenes[k].obstacles.push_back(agent.modes[m]);
                indices_[k][j] = m;
            }
        }
    }
}

void GuidedBranching::Label(Decision& tree) const {
    for (std::size_t j = 0; j < indices_.size(); ++j)
        tree.branches[j].mode_indices = indices_[j];
}
}  // namespace autonomy::planning::behavior::detail
