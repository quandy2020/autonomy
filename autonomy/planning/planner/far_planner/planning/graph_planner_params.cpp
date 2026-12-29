/*
 * Copyright 2026 The Openbot Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @file graph_planner_params.cpp
 * @brief GraphPlanner algorithm parameters (implementation).
 */

#include "autonomy/planning/planner/far_planner/planning/graph_planner_params.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

GraphPlannerParams::GraphPlannerParams() = default;

void GraphPlannerParams::Load(const SchedulerOptions& scheduler_options) {
    converge_distance_ = scheduler_options.converge_dist;
    adjust_radius_ = scheduler_options.goal_adjust_radius;
    free_threshold_ = scheduler_options.free_counter_thred;
    votes_size_ = scheduler_options.reach_goal_vote_size;
    momentum_threshold_ = scheduler_options.path_momentum_thred;
    momentum_distance_ = scheduler_options.momentum_distance > 0.0f
                             ? scheduler_options.momentum_distance
                             : scheduler_options.robot_diameter / 2.0f;
    is_autoswitch_ = scheduler_options.is_attempt_autoswitch;
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
