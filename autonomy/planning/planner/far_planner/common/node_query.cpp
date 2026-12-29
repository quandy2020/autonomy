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
 * @file node_query.cpp
 * @brief Range tests, stack helpers, and vote tallies (implementation).
 */

#include "autonomy/planning/planner/far_planner/common/node_query.hpp"

#include <cmath>
#include <numeric>

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

void NodeQuery::EraseNodeFromStack(const NavigationNode::SharedPtr& node, std::vector<NavigationNode::SharedPtr>& stack) {
    stack.erase(std::remove(stack.begin(), stack.end(), node), stack.end());
}

bool NodeQuery::IsPointInLocalRange(const Point3D& point, bool is_large_height) {
    const auto& context = PlannerContext::Active();
    const float height = is_large_height ? context.height_tolerance + context.height_voxel : context.height_tolerance;
    const float range_squared = context.sensor_range * context.sensor_range;
    return NodeQuery::IsPointInToleratedHeight(point, height) &&
           (point - context.odometry_position).SquaredNorm() < range_squared;
}

bool NodeQuery::IsPointInMarginRange(const Point3D& point) {
    const auto& context = PlannerContext::Active();
    const float range_squared = context.margin_distance * context.margin_distance;
    return NodeQuery::IsPointInToleratedHeight(point, context.margin_height) &&
           (point - context.odometry_position).SquaredNorm() < range_squared;
}

bool NodeQuery::IsVoteTrue(const std::deque<int>& votes, bool is_balanced) {
    const int count = static_cast<int>(votes.size());
    const float sum = static_cast<float>(std::accumulate(votes.begin(), votes.end(), 0));
    const float factor = is_balanced ? 2.0f : 3.0f;
    return sum > std::floor(static_cast<float>(count) / factor);
}

int NodeQuery::VoteRankInVotes(int count, const std::vector<int>& ordered_votes) {
    int index = 0;
    while (index < static_cast<int>(ordered_votes.size()) && count < ordered_votes[index]) {
        ++index;
    }
    return index;
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
