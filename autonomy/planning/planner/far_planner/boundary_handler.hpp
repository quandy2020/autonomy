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
 * @file boundary_handler.hpp
 * @brief FAR boundary_handler: order mapped-window edges into a closed contour.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_BOUNDARY_HANDLER_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_BOUNDARY_HANDLER_HPP_

#include <optional>
#include <vector>

#include "autolink/common/macros.hpp"
#include "autonomy/common/observation/data/map_reader.hpp"
#include "autonomy/planning/planner/far_planner/visibility_graph.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::BoundaryHandler
 * @brief Trace the mapped-area window into one ordered boundary polygon.
 *
 * FAR `boundary_handler` publishes a navigation-boundary vertex chain. The
 * native port uses the occupancy-grid window edge (and free cells that touch
 * unknown space) so topology mode has a closed enclosing contour instead of a
 * frontier mesh.
 */
class BoundaryHandler {
public:

    /**
     * @brief SharedPtr / ConstSharedPtr aliases and Class::make_shared().
     */
    AUTOLINK_SHARED_PTR_DEFINITIONS(BoundaryHandler)

    /**
     * @brief Delete default constructor.
     */
    BoundaryHandler() = delete;

    /**
     * @brief Extract one closed window-edge contour, counter-clockwise.
     * @param[in] view Immutable map snapshot.
     * @param[in] robot Optional pose used to set robot_inside.
     * @param[in] sample_step Arc-length resampling, metres; 0 keeps every cell.
     * @return Empty when the grid is degenerate.
     */
    static std::vector<ContourPolygon> Extract(
        const perception::MapReadView& view,
        const std::optional<Pose2d>& robot = std::nullopt,
        double sample_step = 0.45);
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

/*
 * AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_BOUNDARY_HANDLER_HPP_
 */
#endif
