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
 * @file cvar.cpp
 * @brief Exact finite-support CVaR linear program (implementation).
 */
#include "autonomy/planning/behavior/policy/cvar.hpp"
#include <algorithm>
#include <numeric>
namespace autonomy::planning::behavior::detail {

void Cvar::TailWeights(const Decision& tree, double alpha,
                       std::vector<double>& weights) {
    const std::size_t count = tree.branches.size();
    std::vector<std::size_t> order(count);
    std::iota(order.begin(), order.end(), 0);
    std::stable_sort(order.begin(), order.end(), [&](std::size_t a,
                                                     std::size_t b) {
        return tree.branches[a].cost > tree.branches[b].cost;
    });
    weights.assign(count, 0.0);
    const double inv_tail = 1.0 / (1.0 - alpha);
    double remaining = 1.0;
    for (std::size_t i : order) {
        weights[i] =
            std::min(remaining, tree.branches[i].probability * inv_tail);
        remaining -= weights[i];
        if (remaining <= 0.0)
            break;
    }
}

std::vector<double> Cvar::TailWeights(const Decision& tree, double alpha) {
    std::vector<double> weights;
    TailWeights(tree, alpha, weights);
    return weights;
}

double Cvar::TailCost(const Decision& tree, double alpha) {
    const auto weights = TailWeights(tree, alpha);
    double cost = 0.0;
    for (std::size_t i = 0; i < tree.branches.size(); ++i)
        cost += weights[i] * tree.branches[i].cost;
    return cost;
}

}  // namespace autonomy::planning::behavior::detail
