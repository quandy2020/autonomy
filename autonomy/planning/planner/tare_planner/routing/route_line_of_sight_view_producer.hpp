/* Copyright 2026 The Openbot Authors. */
/**
 * @file route_line_of_sight_view_producer.hpp
 * @brief Immutable planar and measured-3-D route line-of-sight adapter.
 */
#pragma once

#include <cstddef>
#include <functional>
#include <memory>
#include <optional>

#include "autonomy/common/navigation/reachability.hpp"
#include "autonomy/common/observation/data/map_reader.hpp"
#include "autonomy/planning/planner/tare_planner/routing/route_lookahead_selector.hpp"
#include "autonomy/planning/planner/tare_planner/viewpoint/rolling_viewpoint_field.hpp"

#include "autonomy/planning/planner/tare_planner/routing/route_los_options.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Produces provenance-bound LOS views without owning routes or a graph.
 * @details Each produced checker retains only immutable planar and measured 3-D
 * geometry snapshots. Unknown or missing clearance always fails closed.
 */
class RouteLineOfSightViewProducer final
{
public:
    /**
     * @brief Validates and freezes the physical-body and work-limit policy.
     * @throws std::invalid_argument If numeric geometry or the work bound is
     * invalid.
     * @param[in] options Body clearance margins and query work bound.
     */
    explicit RouteLineOfSightViewProducer(
        RouteLineOfSightViewProducerOptions options);

    /**
     * @brief Compose one immutable planar and 3-D LOS query view.
     * @param[in] map Planar geometry and synchronized measured-volume provenance.
     * @param[in] field Immutable rolling 3-D clearance view derived from that
     * volume.
     * @param[in] canceled Optional cancellation source, called without map locks.
     * @return No view when evidence is absent, stale, or identity-mismatched.
     */
    std::optional<RouteLineOfSightView> Produce(
        const perception::MapReadView& map,
        std::shared_ptr<const RollingViewpointFieldView> field,
        std::function<bool()> canceled = {}) const;

private:
    // Validated body dimensions and work limits for new query views.
    RouteLineOfSightViewProducerOptions options_;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
