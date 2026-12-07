/* Copyright 2026 The Openbot Authors. */
/**
 * @file viewpoint_sampler.hpp
 * @brief Resumable candidate enumeration with explicit examination budgets.
 */
#pragma once

#include <automsgs/msgs/geometry_msgs/polygon.pb.h>

#include <functional>
#include <memory>
#include <optional>
#include <vector>

#include "autonomy/common/navigation/reachability.hpp"
#include "autonomy/planning/planner/tare_planner/region/region_manager.hpp"
#include "autonomy/planning/planner/tare_planner/viewpoint/rolling_viewpoint_field.hpp"
#include "autonomy/planning/planner/tare_planner/viewpoint/viewpoint_evaluator.hpp"

#include "autonomy/planning/planner/tare_planner/viewpoint/viewpoint_sampling_options.hpp"
#include "autonomy/planning/planner/tare_planner/viewpoint/viewpoint_sampling_result.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Enumerates finite grid/yaw candidates without dropping page progress.
 */
class ViewpointSampler
{
public:
    /**
     * @brief Samples a page from immutable geometry and requirement snapshots.
     * @param[in] start Known current robot pose used by the reachability field.
     * @param[in] map Consumer-owned geometry and coordinate epoch.
     * @param[in] coverage Required work and measured quality ledger.
     * @param[in] evaluator Sensor-specific visibility predictor.
     * @param[in] regions Stable region assignment for accepted views.
     * @param[in] active Sources supported by current sensing and localization.
     * @param[in] safety Footprint and clearance policy; existing inflation is
     * respected.
     * @param[in] options Candidate, examination and prediction limits.
     * @param[in] sweep True enumerates every grid position without coarse stride.
     * @param[in] cursor First slot in this page; cancellation preserves this
     * progress.
     * @param[in] cancel_checker Cooperative cancellation, including field
     * preparation.
     * @param[in] viewpoint_field Optional immutable measured 3-D clearance gate.
     * @throws std::invalid_argument For invalid options, domain size or stride.
     * The slot budget bounds enumeration only. Reachability-field construction
     * and each visibility prediction retain their own work and cancellation
     * cost.
     * @return Admissible views and the cursor for the next page.
     */
    ViewpointSamplingResult Sample(
        const Pose2d& start, const MapReadView& map,
        const CoverageState& coverage, const ViewpointEvaluator& evaluator,
        const RegionManager& regions, perception::SensorMask active,
        autonomy::navigation::SafetyOptions safety,
        ViewpointSamplingOptions options = {}, bool sweep = false,
        std::size_t cursor = 0,
        const std::function<bool()>& cancel_checker = {},
        std::shared_ptr<const RollingViewpointFieldView> viewpoint_field = {})
        const;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
