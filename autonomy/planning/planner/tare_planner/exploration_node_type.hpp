/* Copyright 2026 The Openbot Authors. */
/**
 * @file exploration_node_type.hpp
 * @brief Semantic roles for points on an exploration path.
 */
#pragma once

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Semantic exploration waypoint kinds. Values match upstream TARE.
 */
enum class ExplorationNodeType {
    // Measured robot position.
    kRobot = 0,

    // Selected representative in the global tour.
    kGlobalViewpoint = 1,

    // Previously selected lookahead waypoint.
    kLookahead = 2,

    // Intermediate node on a global route leg.
    kGlobalViaPoint = 3,

    // Selected observation pose in the local tour.
    kLocalViewpoint = 4,

    // Requested return destination.
    kHome = 5,

    // Entry boundary of the local tour.
    kLocalPathStart = 6,

    // Exit boundary of the local tour.
    kLocalPathEnd = 8,

    // Intermediate node on a local route leg.
    kLocalViaPoint = 10,
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
