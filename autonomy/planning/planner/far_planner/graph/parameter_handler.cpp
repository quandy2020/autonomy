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
 * @file parameter_handler.cpp
 * @brief DynamicGraph and GraphMessenger algorithm parameters (implementation).
 */

#include "autonomy/planning/planner/far_planner/graph/parameter_handler.hpp"

#include "autonomy/planning/planner/far_planner/common/planner_context.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

ParameterHandler::ParameterHandler() = default;

void ParameterHandler::Load(const SchedulerOptions& scheduler_options) {
    const PlannerContext& context = PlannerContext::Active();
    votes_size_ = scheduler_options.connect_votes_size;
    clear_counter_threshold_ = scheduler_options.clear_dumper_thred;
    finalize_threshold_ = scheduler_options.node_finalize_thred;
    pool_size_ = scheduler_options.filter_pool_size;
    filter_position_margin_ = context.navigation_clearance_distance;
    filter_direction_margin_ = context.angle_noise;
    connect_angle_threshold_ = context.accept_alignment;
    frontier_perimeter_threshold_ = context.match_distance * 4.0f;
    robot_id_ = scheduler_options.graph_msger_robot_id;
    frame_id_ = scheduler_options.world_frame;
    // Import matching reuses the same radius as the position filter.
    distance_margin_ = filter_position_margin_;
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
