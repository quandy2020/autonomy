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
 * @file contingency.cpp
 * @brief Risk-aware trajectory tree optimization (implementation).
 */
#include "autonomy/planning/behavior/optimizer/contingency.hpp"
#include <algorithm>
#include <cmath>
#include "autonomy/planning/behavior/policy/cvar.hpp"
#include "autonomy/planning/behavior/model/motion.hpp"
#include "autonomy/planning/behavior/optimizer/riccati.hpp"

namespace autonomy::planning::behavior::detail {
ContingencyOptimizer::ContingencyOptimizer(const Request& request,
                                           const Options& options,
                                           const std::vector<Scenario>& scenes,
                                           const MapCheck& is_free,
                                           const ClearanceCheck& clearance)
    : request_(request),
      options_(options),
      scenes_(scenes),
      is_free_(is_free),
      clearance_(clearance) {}

// Project a local feedback update onto speed and turn limits.
void ContingencyOptimizer::Apply(const State& a, const State& b,
                                 const Gain& gain, double scale,
                                 const Options& o, const State& current,
                                 State& out) {
    Eigen::Matrix<double, 5, 1> deviation;
    deviation << current.position.x() - a.position.x(),
        current.position.y() - a.position.y(), current.yaw - a.yaw,
        current.speed - a.speed, scale;
    const Eigen::Vector2d update = gain * deviation;
    const double dv = o.acceleration() * o.dt();
    const double limit = o.max_yaw_rate() * o.dt();
    double speed = std::clamp(
        current.speed + std::clamp(b.speed - a.speed + update.x(), -dv, dv), 0.,
        o.max_speed());
    double turn = std::clamp(b.yaw - a.yaw + update.y(), -limit, limit);
    MotionModel::ClampControl(current, o, speed, turn);
    MotionModel::Integrate(current, speed, turn, o, out);
}

// Reintegrate a trial tree, checking every scene even at zero LP
// weight.
bool ContingencyOptimizer::Forward(const TreeTopology& topology,
                                   const Decision& tree,
                                   const std::vector<Gain>& gains,
                                   double scale) {
    const int n = static_cast<int>(tree.branches.size());
    for (int j = 0; j < n; ++j) {
        AgentProgress progress;
        auto& branch = trial_.branches[j];
        auto& path = branch.trajectory;
        const auto& ref = tree.branches[j].trajectory;
        double cost =
            options_.switch_cost() * ((tree.action != request_.ongoing) +
                                      (tree.action != branch.next));
        for (int i = 0; i < options_.steps(); ++i) {
            const auto& a = path[i];
            auto& b = path[i + 1];
            if (i > 0) {
                const int owner = topology.Owner(i, j);
                if (owner != j)
                    b = trial_.branches[owner].trajectory[i + 1];
                else {
                    const int index = i * n + j;
                    const auto action =
                        i < branch.switch_step ? tree.action : branch.next;
                    if (action == kBrake) {
                        double brake_speed = std::max(
                            0.,
                            a.speed - options_.dt() * options_.acceleration());
                        double brake_turn = 0.0;
                        MotionModel::ClampControl(a, options_, brake_speed,
                                                  brake_turn);
                        MotionModel::Integrate(a, brake_speed, brake_turn,
                                               options_, b);
                    } else
                        Apply(ref[i], ref[i + 1], gains[index], scale, options_,
                              a, b);
                    if (!Scene::Finite(b.position) || !std::isfinite(b.yaw) ||
                        !std::isfinite(b.speed) ||
                        !Scene::FootprintFree(a, b, options_, is_free_))
                        return false;
                }
            }
            cost +=
                MotionModel::MotionLoss(a, b, request_.local_goal, options_) +
                MotionModel::ProximityLoss(
                    a, b, scenes_[j], i, options_,
                    options_.model_yielding() ? &progress : nullptr);
            if (!std::isfinite(cost))
                return false;
        }
        branch.cost =
            cost + Scene::Distance(path[options_.steps()].position,
                                   request_.local_goal);
    }
    trial_.cost = Cvar::TailCost(trial_, options_.alpha());
    return trial_.cost + options_.improvement_tolerance() *
                             std::max(1., std::abs(tree.cost)) <
           tree.cost;
}

void ContingencyOptimizer::Refine(Decision& tree) {
    if (options_.refinement_iterations() == 0 || tree.branches.size() < 2)
        return;
    const TreeTopology topology(tree, options_.steps());
    trial_ = tree;
    double damping = 0.1;
    constexpr double kMinDamping = 1e-3;
    constexpr double kMaxDamping = 100.0;
    for (int iter = 0; iter < options_.refinement_iterations(); ++iter) {
        bool improved = false;
        while (damping <= kMaxDamping) {
            RiccatiSolver::Backward(topology, tree, request_.local_goal,
                                    options_, scenes_, damping, gains_,
                                    clearance_, &riccati_ws_);
            for (double scale : {1.0, 0.5, 0.25, 0.125}) {
                if (Forward(topology, tree, gains_, scale)) {
                    std::swap(tree, trial_);
                    damping = std::max(kMinDamping, 0.5 * damping);
                    improved = true;
                    break;
                }
            }
            if (improved)
                break;
            // Increase Levenberg-Marquardt damping on line-search rejection.
            damping *= 4.0;
        }
        if (!improved)
            break;
    }
}
}  // namespace autonomy::planning::behavior::detail
