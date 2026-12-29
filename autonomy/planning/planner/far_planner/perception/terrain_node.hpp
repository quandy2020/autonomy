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
 * @file terrain_node.hpp
 * @brief Terrain grid search node.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_TERRAIN_NODE_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_TERRAIN_NODE_HPP_

#include <memory>

#include "autonomy/planning/planner/far_planner/common/point.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::TerrainNode
 * @brief One cell of the local terrain A* grid.
 *
 * Fields stay public because TerrainPlanner treats the node as algorithm
 * state, matching NavigationNode.
 */
class TerrainNode {
public:
    /**
     * @class autonomy::planning::planner::far_planner::TerrainNode::FScoreGreater
     * @brief Max-heap comparator on `f_score`.
     */
    class FScoreGreater {
    public:
        /**
         * @brief True if `left` has a larger f-score than `right`.
         * @param[in] left Left-hand node.
         * @param[in] right Right-hand node.
         * @return true when `left` should sink below `right` in a min-heap of scores.
         */
        bool operator()(const std::shared_ptr<TerrainNode>& left,
                        const std::shared_ptr<TerrainNode>& right) const;
    };

    /**
     * @brief Construct an unoccupied node with unset scores.
     */
    TerrainNode();

    int id = 0;
    Point3D position;
    bool is_occupied = false;
    float f_score = 0.f;
    float graph_score = 0.f;
    std::shared_ptr<TerrainNode> parent;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_TERRAIN_NODE_HPP_
