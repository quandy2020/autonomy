/* Copyright 2026 The Openbot Authors. */
/**
 * @file route_lookahead_selector.hpp
 * @brief Provenance-checked arc-length lookahead over immutable Vista routes.
 */
#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <string_view>

#include "autonomy/planning/planner/far_planner/route_planner.hpp"

#include "autonomy/planning/planner/tare_planner/routing/route_los_status.hpp"
#include "autonomy/planning/planner/tare_planner/routing/route_los_view.hpp"
#include "autonomy/planning/planner/tare_planner/routing/route_lookahead_status.hpp"
#include "autonomy/planning/planner/tare_planner/routing/route_lookahead_result.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Selects a bounded lookahead without owning a route graph.
 * @details A failing next route node clamps selection to the preceding visible
 * node. Missing or mismatched measured-geometry provenance always fails closed.
 */
class RouteLookaheadSelector
{
public:
    /**
     * @brief Select by polyline arc length after strict Vista provenance
     * checks.
     * @param[in] route Immutable route produced by the sole Vista graph owner.
     * @param[in] start Exact measured start bound to this immutable route leg.
     * @param[in] goal Exact final goal bound to this immutable route leg.
     * @param[in] lookahead_distance Positive desired route arc length in meters.
     * @param[in] expected_epoch Current accepted map epoch.
     * @param[in] expected_geometry_revision Current accepted geometry revision.
     * @param[in] expected_frame Current accepted world frame.
     * @param[in] expected_field_generation Current immutable 3-D field generation;
     * required and nonzero only when LOS is enabled.
     * @param[in] line_of_sight Null to disable LOS; otherwise provenance must
     * match.
     * @param[in] canceled Optional cancellation check; never called under a map
     * lock.
     * @return Selection outcome, selected pose and its progress along the route.
     */
    RouteLookaheadResult Select(
        const planning::planner::far_planner::FarRoute& route,
        const autonomy::navigation::Pose2d& start,
        const autonomy::navigation::Pose2d& goal, double lookahead_distance,
        std::uint64_t expected_epoch, std::uint64_t expected_geometry_revision,
        std::string_view expected_frame,
        std::uint64_t expected_field_generation = 0,
        const RouteLineOfSightView* line_of_sight = nullptr,
        const std::function<bool()>& canceled = {}) const;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
