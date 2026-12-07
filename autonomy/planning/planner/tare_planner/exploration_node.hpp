/*
 * Copyright (c) 2021, Chao Cao.
 * Native adaptation Copyright 2026 The Openbot Authors.
 *
 * Based on TARE's exploration_path::Node, distributed under BSD terms.
 */

/**
 * @file exploration_node.hpp
 * @brief Position and role of one point on an exploration path.
 */
#pragma once

#include <Eigen/Core>

#include "autonomy/planning/planner/tare_planner/exploration_node_type.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief One waypoint and its exploration-only metadata.
 */
struct ExplorationNode {
    // Position in the path frame, in metres.
    Eigen::Vector3d position = Eigen::Vector3d::Zero();

    // Waypoint role used by local and global coverage planning.
    ExplorationNodeType type = ExplorationNodeType::kLocalViaPoint;

    // Local viewpoint index, or -1 when absent.
    int local_viewpoint_index = -1;

    // Keypose graph node index, or -1 when absent.
    int keypose_graph_node_index = -1;

    // Global subspace index, or -1 when absent.
    int global_subspace_index = -1;

    // True when this node does not require an observation stop.
    bool nonstop = false;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
