/*
 * Copyright (c) 2021, Chao Cao.
 * Native adaptation Copyright 2026 The Openbot Authors.
 *
 * Based on TARE's exploration_path implementation, distributed under BSD terms.
 */

/**
 * @file exploration_path.hpp
 * @brief Ordered exploration nodes and native path conversion.
 */
#pragma once

#include <vector>

#include <automsgs/msgs/nav_msgs/path.pb.h>

#include "autonomy/planning/planner/tare_planner/exploration_node.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Ordered TARE exploration nodes with native geometry serialization.
 */
class ExplorationPath {
public:
    /**
     * @brief Append a node unless it matches the preceding TARE waypoint.
     * @param[in] node Valid finite waypoint in this path's coordinate frame.
     * @return True if appended; false for nonfinite or duplicate positions.
     */
    bool Append(const ExplorationNode& node);

    /**
     * @brief Append another path with the same coordinate frame.
     * @param[in] path Ordered source nodes. Self-append is ignored.
     */
    void Append(const ExplorationPath& path);

    /**
     * @brief Reverse the order of the nodes, preserving their roles and indices.
     */
    void Reverse();

    /**
     * @brief Compute the accumulated three-dimensional chord length.
     * @return Path length in metres, or zero with fewer than two nodes.
     */
    double Length() const;

    /**
     * @brief Read the ordered exploration nodes.
     * @return Borrowed sequence, valid until the path is mutated or destroyed.
     */
    const std::vector<ExplorationNode>& nodes() const { return nodes_; }

    /**
     * @brief Export position geometry as a native Path for visualization or exchange.
     * @param[in] header Coordinate frame and timestamp shared by all exported poses.
     * @return Path with valid identity orientations. Exploration roles remain in this class.
     */
    automsgs::msgs::nav_msgs::Path ToPath(
        const automsgs::msgs::std_msgs::Header& header) const;

    /**
     * @brief Replace the current nodes with native path positions in the given frame.
     * @param[in] path Native path. Each explicit pose frame must match its header frame.
     * @return True on success. Invalid positions or frames leave the old nodes intact.
     * @details Import preserves ordering and duplicate positions. Roles and indices are
     *          initialized to local via points because Path carries no TARE metadata.
     */
    bool FromPath(const automsgs::msgs::nav_msgs::Path& path);

private:
    // Ordered semantic exploration nodes.
    std::vector<ExplorationNode> nodes_;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
