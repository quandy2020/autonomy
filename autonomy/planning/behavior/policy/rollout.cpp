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
 * @file rollout.cpp
 * @brief Expand single-switch policies while reusing their common history (implementation).
 */
#include "autonomy/planning/behavior/policy/rollout.hpp"
#include "autonomy/common/math/math_utils.hpp"
#include "autonomy/planning/behavior/model/motion.hpp"
#include "autonomy/planning/behavior/model/scene.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>

namespace autonomy::planning::behavior::detail {

Rollout::Rollout(const Request& request, const Options& options,
                 const std::vector<Scenario>& scenes, const MapCheck& is_free)
    : request_(request),
      options_(options),
      scenes_(scenes),
      is_free_(is_free) {}

// Adapted from HKUST EPSILON util/eudm_planner (dcp_tree.cc and
// eudm_planner.cc). See EPSILON.LICENSE.
// Integrate a speed-limited unicycle with goal-relative steering.
void Rollout::Advance(const State& s, State& out, Action action,
                      const Point& goal, const Options& o) {
    const double distance = Scene::Distance(s.position, goal);
    const double side = (action == Action::kLeft) - (action == Action::kRight);
    const double heading =
        std::atan2(goal.y() - s.position.y(), goal.x() - s.position.x()) +
        side * std::min(0.85, distance);
    const double error = autonomy::common::math::AngleDiff(s.yaw, heading);
    const double limit = o.max_yaw_rate() * o.dt();
    double turn = action == Action::kBrake || distance < 0.02
                      ? 0
                      : std::clamp(error, -limit, limit);
    const double cruise =
        action == Action::kYield ? 0.3 * o.max_speed() : o.max_speed();
    const double target =
        action == Action::kBrake
            ? 0
            : std::min(cruise, distance * 2) * std::max(0.0, std::cos(error));
    const double dv = o.acceleration() * o.dt();
    double speed = s.speed + std::clamp(target - s.speed, -dv, dv);
    MotionModel::ClampControl(s, o, speed, turn);
    MotionModel::Integrate(s, speed, turn, o, out);
}

// Append a collision-checked step and accumulate per-scene losses.
// @return False when no scene can use any continuation of this prefix.
bool Rollout::Append(Script& script, Action action, double& effort) const {
    const int i = static_cast<int>(script.path.size()) - 1;
    script.path.emplace_back();
    const State& a = script.path[i];
    State& b = script.path[i + 1];
    Advance(a, b, action, request_.local_goal, options_);
    if (!Scene::Finite(b.position) || !std::isfinite(b.yaw) ||
        !std::isfinite(b.speed) ||
        !Scene::FootprintFree(a, b, options_, is_free_)) {
        return false;
    }
    bool feasible = false;
    effort += MotionModel::MotionLoss(a, b, request_.local_goal, options_);
    auto& losses = script.costs;
    for (std::size_t j = 0; j < scenes_.size(); ++j) {
        if (losses[j] == kBlocked)
            continue;
        losses[j] += MotionModel::ProximityLoss(
            a, b, scenes_[j], i, options_,
            options_.model_yielding() ? &script.progress[j] : nullptr);
        feasible |= std::isfinite(losses[j]);
    }
    return feasible;
}

// Complete only the suffix. Reuse buffers across alternative roots.
void Rollout::Complete(Script& out, const Script& prefix, Action next,
                       double effort) const {
    out.path.reserve(options_.steps() + 1);
    out = prefix;
    out.next = next;
    out.change = static_cast<int>(prefix.path.size()) - 1;
    for (int i = out.change; i < options_.steps(); ++i) {
        if (!Append(out, next, effort)) {
            std::fill(out.costs.begin(), out.costs.end(), kBlocked);
            return;
        }
    }
    const double terminal =
        effort +
        Scene::Distance(out.path.back().position, request_.local_goal);
    for (double& cost : out.costs)
        cost += terminal;
}

std::size_t Rollout::Expand(Action first, std::vector<Script>& scripts) const {
    Script prefix;
    prefix.next = first;
    prefix.change = options_.steps();
    prefix.path.reserve(options_.steps() + 1);
    prefix.path.push_back(request_.robot);
    prefix.costs.assign(scenes_.size(), 0.0);
    if (options_.model_yielding())
        prefix.progress.resize(scenes_.size());
    double effort = first == request_.ongoing ? 0 : options_.switch_cost();
    // Track both sums in the original order to preserve ties down to roundoff.
    double switched = effort + options_.switch_cost();
    double increment = 0;
    if (!Append(prefix, first, increment))
        return scripts.size();
    effort += increment;
    switched += increment;
    // Braking is the final alternative at the first switch boundary.
    static_assert(kActions[std::size(kActions) - 1] == Action::kBrake);
    const std::size_t stop =
        first == Action::kBrake ? 0 : std::size(kActions) - 1;
    Script& brake = scripts[stop];
    Complete(brake, prefix, Action::kBrake, stop == 0 ? effort : switched);
    if (!std::all_of(brake.costs.begin(), brake.costs.end(),
                     [](double c) { return std::isfinite(c); }) ||
        brake.path.back().speed > 1e-9)
        return scripts.size();

    std::size_t index = 1;
    for (int step = 1; step < options_.steps(); ++step) {
        for (Action next : kActions) {
            if (next == first)
                continue;
            if (index != stop)
                Complete(scripts[index], prefix, next, switched);
            ++index;
        }
        increment = 0;
        if (!Append(prefix, first, increment)) {
            // Invalidate stale entries left by the preceding root.
            for (; index < scripts.size(); ++index)
                scripts[index].change = 0;
            scripts[0].change = 0;
            return stop;
        }
        effort += increment;
        switched += increment;
    }
    if (stop != 0) {
        scripts[0] = prefix;
        const double terminal =
            effort +
            Scene::Distance(prefix.path.back().position, request_.local_goal);
        for (double& cost : scripts[0].costs)
            cost += terminal;
    }
    return stop;
}

}  // namespace autonomy::planning::behavior::detail
