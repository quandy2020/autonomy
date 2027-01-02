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
 * @file pomdp.cpp
 * @brief Coordinate a single receding-horizon decision (implementation).
 */
#include "autonomy/planning/behavior/pomdp.hpp"
#include <condition_variable>
#include <exception>
#include <iterator>
#include <mutex>
#include <utility>
#include "autonomy/common/task.hpp"
#include "autonomy/common/thread_pool.hpp"
#include "autonomy/planning/behavior/belief/branching.hpp"
#include "autonomy/planning/behavior/optimizer/contingency.hpp"
#include "autonomy/planning/behavior/optimizer/corridor.hpp"
#include "autonomy/planning/behavior/model/decision_types.hpp"
#include "autonomy/planning/behavior/policy/risk.hpp"
#include "autonomy/planning/behavior/policy/rollout.hpp"
#include "autonomy/planning/behavior/model/scene.hpp"

namespace autonomy::planning::behavior {
PomdpPlanner::PomdpPlanner(Options options)
    : options_(ResolveOptions(options)) {}
PomdpPlanner::~PomdpPlanner() = default;
PomdpPlanner::PomdpPlanner(PomdpPlanner&&) noexcept = default;
PomdpPlanner& PomdpPlanner::operator=(PomdpPlanner&&) noexcept = default;
void PomdpPlanner::Reset() {
    beliefs_.Reset();
}
Decision PomdpPlanner::Plan(const Request& input, const MapCheck& is_free,
                            const ClearanceCheck& clearance) {
    Request filtered;
    if (input.observation_time.has_value())
        filtered = input;
    const Request& request = input.observation_time.has_value() ? filtered : input;
    auto& scenes = scenes_;
    const auto& options = options_;
    if (!detail::InputValidator::ValidInput(request, options) ||
        !detail::Scene::Prepare(request, options, scenes))
        return {};
    detail::GuidedBranching branching(request, options);
    if (!branching.Validate())
        return {};
    if (request.observation_time.has_value()) {
        if (!beliefs_.Update(filtered, options.observation_sigma(),
                             options.dt() * options.steps()))
            return {};
    } else
        beliefs_.Reset();
    const auto count = std::size(detail::Rollout::kActions);
    workspaces_.resize(options.parallel_roots() ? count : 1);
    if (options.parallel_roots()) {
        if (!pool_) {
            pool_ = std::make_unique<autonomy::common::ThreadPool>(
                static_cast<int>(count));
        }
        candidates_.resize(count);
        std::mutex done_mutex;
        std::condition_variable done_cv;
        std::size_t remaining = count;
        std::exception_ptr error;
        for (std::size_t i = 0; i < count; ++i) {
            auto task = std::make_unique<autonomy::common::Task>();
            task->SetWorkItem([&, i] {
                std::exception_ptr local_error;
                try {
                    candidates_[i] = EvaluateRoot(detail::Rollout::kActions[i],
                                                  request, is_free, clearance,
                                                  workspaces_[i]);
                } catch (...) {
                    local_error = std::current_exception();
                }
                std::lock_guard<std::mutex> lock(done_mutex);
                if (local_error && !error)
                    error = local_error;
                if (--remaining == 0)
                    done_cv.notify_one();
            });
            pool_->Schedule(std::move(task));
        }
        std::unique_lock<std::mutex> lock(done_mutex);
        done_cv.wait(lock, [&] { return remaining == 0; });
        if (error)
            std::rethrow_exception(error);
    }
    Decision result;
    result.status = kInfeasible;
    result.cost = detail::Rollout::kBlocked;
    // Commit in action order, independent of worker completion order.
    for (std::size_t i = 0; i < count; ++i) {
        auto tree = options.parallel_roots()
                        ? std::move(candidates_[i])
                        : EvaluateRoot(detail::Rollout::kActions[i], request,
                                       is_free, clearance, workspaces_[0]);
        if (tree.status == kSuccess && tree.cost < result.cost)
            std::swap(result, tree);
    }
    if (result.status == kSuccess && options.corridor_radius() > 0) {
        if (!request.predictions.empty())
            branching.Build(result.action, scenes);
        detail::CorridorSmoother::Fit(result, options, scenes, is_free);
    }
    return result;
}

Decision PomdpPlanner::EvaluateRoot(Action first, const Request& request,
                                    const MapCheck& is_free,
                                    const ClearanceCheck& clearance,
                                    std::vector<detail::Script>& scripts) const {
    detail::GuidedBranching branching(request, options_);
    std::vector<Scenario> conditioned;
    if (!request.predictions.empty())
        branching.Build(first, conditioned);
    const auto& scenes = conditioned.empty() ? scenes_ : conditioned;
    detail::Rollout rollout(request, options_, scenes, is_free);
    scripts.resize(1 + (std::size(detail::Rollout::kActions) - 1) *
                           (options_.steps() - 1));
    const auto stop = rollout.Expand(first, scripts);
    if (stop == scripts.size())
        return {};
    Decision tree;
    detail::PolicySelector::Evaluate(first, options_, scenes, scripts, stop,
                                     tree);
    if (tree.status != kSuccess)
        return {};
    detail::ContingencyOptimizer optimizer(request, options_, scenes, is_free,
                                           clearance);
    optimizer.Refine(tree);
    branching.Label(tree);
    return tree;
}
}  // namespace autonomy::planning::behavior
